/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "app_fatfs.h"
#include <math.h>
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "sd_functions.h"
#include "stdio.h"
#include "sd_benchmark.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
//tempthermistor defines
#define ADC_BUF_LEN 90

#define maxadc      4095.0f
#define fixedresi  100000.0f
#define r0          100000.0f
#define beta        3950.0f
#define t0          298.0f

//currentsensordefines
#define ADC_BUF_LEN2 300
#define ADC_MAX     4095.0f
#define CAL_SAMPLES 5
#define ADC_REF     3.30f
#define SENSITIVITY 0.004167f

//cspinsdcard
#define SD_CS_Pin GPIO_PIN_6
#define SD_CS_GPIO_Port GPIOB

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MLX90614_ADDR        (0x5A << 1)
#define MLX_REG_TA           0x06   // Ambient
#define MLX_REG_TOBJ1        0x07


//voltage sensor
#define ADC_MAX_COUNTS   4095.0f
#define VREF             3.3f
#define VOUT_MAX         3.25f
#define PRIMARY_MAX_V    100.0f
volatile uint16_t adc_dma_buffer;
uint16_t adc;

int count=0;
/*
#define ADC3_BUF_LEN        64

#define ADC_REF_VOLT        3.3f
#define ADC_MAX_COUNTS     4095.0f

#define LV20_RM_OHMS       100.0f
#define LV20_KN_RATIO      2.5f

*/
//rpmsensor


#define pi 3.14159
#define diameter 1.049
#define CAPTURE_BUF_LEN 8
#define RPM_TIMEOUT_MS 2500
#define pulseonerev 2

volatile uint16_t ic_buf[CAPTURE_BUF_LEN];
volatile uint8_t edge_seen = 0;

volatile uint32_t period_us = 0;
volatile float rpm = 0.0f;
volatile uint32_t last_edge_tick = 0;
volatile float speed=0.0;
//mlx
volatile uint8_t mlx_dma_busy = 0;
volatile uint8_t mlx_dma_done = 0;

uint8_t  mlx_rx_buf[3];
uint8_t  mlx_current_reg = 0;

volatile uint16_t mlx_raw_ambient = 0;
volatile uint16_t mlx_raw_object  = 0;

volatile float mlx_ambient_c = 0.0f;
volatile float mlx_object_c  = 0.0f;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
//currentsensor volatile
uint16_t adcbuf2[ADC_BUF_LEN2];
volatile float avgadc;
volatile float vmeas;
volatile float current;
volatile float current_filt;
volatile float midvolt;
volatile uint8_t newdata2;
/* USER CODE END PM */
//sdcard
#define LOG_BUFFER_SIZE 40
/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
ADC_HandleTypeDef hadc3;
DMA_HandleTypeDef hdma_adc1;
DMA_HandleTypeDef hdma_adc2;
DMA_HandleTypeDef hdma_adc3;

FDCAN_HandleTypeDef hfdcan1;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;
I2C_HandleTypeDef hi2c3;
DMA_HandleTypeDef hdma_i2c1_rx;
DMA_HandleTypeDef hdma_i2c1_tx;
DMA_HandleTypeDef hdma_i2c2_rx;
DMA_HandleTypeDef hdma_i2c2_tx;
DMA_HandleTypeDef hdma_i2c3_rx;
DMA_HandleTypeDef hdma_i2c3_tx;

UART_HandleTypeDef hlpuart1;
UART_HandleTypeDef huart1;

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_rx;
DMA_HandleTypeDef hdma_spi1_tx;

TIM_HandleTypeDef htim3;
DMA_HandleTypeDef hdma_tim3_ch2;

/* USER CODE BEGIN PV */
//voltagesensor
/*
uint16_t adc3_buf[ADC3_BUF_LEN];
volatile uint8_t newdata3 = 0;
float lv20_adc_voltage = 0.0f;
float lv20_secondary_current = 0.0f;
float lv20_primary_voltage = 0.0f;
*/

//thermist variables
volatile uint32_t adcval=0;
volatile uint16_t adcbuf[ADC_BUF_LEN];
volatile float temperature=0;
volatile float thermresi=0;
volatile float vdd=0;
volatile float voltage=0;
int16_t temp_int;
volatile uint8_t newdata = 0;
volatile uint16_t vrefintadc = 0;

//can array variables
FDCAN_TxHeaderTypeDef TxHeader;
FDCAN_RxHeaderTypeDef RxHeader;
int16_t TxData[8];
int16_t RxData[8];
uint8_t i=10;
uint8_t j=0;
//bno variables

#define BNO055_I2C_ADDR        (0x28 << 1)
#define BNO055_EULER_H_LSB     0x1A
#define BNO055_LIA_X_LSB     0x28


uint8_t  bno055_rx_buf[6];

volatile uint8_t bno055_dma_busy = 0;
volatile uint32_t bno055_dma_tick = 0;
int16_t yaw_deg;
int16_t roll_deg;
int16_t pitch_deg;


uint8_t lia_rx[6];


int16_t lia_x_raw;
int16_t lia_y_raw;
int16_t lia_z_raw;


float lia_x_ms2;
float lia_y_ms2;
float lia_z_ms2;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_I2C3_Init(void);
static void MX_ADC3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_SPI1_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
//bno
void BNO055_Init(void);
void BNO055_ReadEuler_DMA(void);
//current and temp
void currentfun(void);
void calibrate_midpoint(void);
void tempconvert(void);
//pnp
void Process_DMA_Captures(uint8_t start, uint8_t end);

/* USER CODE END PFP */
//buffers
volatile float live_buf[4];

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


//mlx

static float MLX_RawToCelsius(uint16_t raw)
{
    return (float)raw * 0.02f - 273.15f;
}

void MLX90614_ReadReg_DMA(uint8_t reg)
{
    if (mlx_dma_busy) return;

    mlx_dma_busy   = 1;
    mlx_dma_done   = 0;
    mlx_current_reg = reg;

    HAL_I2C_Mem_Read_DMA(&hi2c2,
                         MLX90614_ADDR,
                         reg,
                         I2C_MEMADD_SIZE_8BIT,
                         mlx_rx_buf,
                         3);
}


void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c2)
    {
        mlx_dma_busy = 0;
    }
}

void MLX90614_ProcessDMA(void)
{
    uint16_t raw = (mlx_rx_buf[1] << 8) | mlx_rx_buf[0];

    if (mlx_current_reg == MLX_REG_TA)
    {
        mlx_raw_ambient = raw;
        mlx_ambient_c   = MLX_RawToCelsius(raw);
    }
    else if (mlx_current_reg == MLX_REG_TOBJ1)
    {
        mlx_raw_object = raw;
        mlx_object_c   = MLX_RawToCelsius(raw);
    }
}

//thermistor

void tempconvert(void)
{
    uint32_t thermsum = 0;
    uint32_t vrefsum = 0;

    for(int i = 0; i < ADC_BUF_LEN / 2; i++) {
        thermsum += adcbuf[2*i];
        vrefsum  += adcbuf[2*i+1];
    }

    float avgTherm = (float)thermsum / (ADC_BUF_LEN / 2);
     vrefintadc = (uint16_t)(vrefsum / (ADC_BUF_LEN / 2));




   vdd = __HAL_ADC_CALC_VREFANALOG_VOLTAGE(vrefintadc, ADC_RESOLUTION_12B) / 1000.0f;

    voltage = (avgTherm * vdd) / maxadc;


    thermresi = fixedresi * (voltage / (vdd - voltage));


    float tempK = 1.0f / ((1.0f / t0) + (logf(thermresi / r0) / beta));
    temperature = tempK - 273.15f;

}


void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0,&RxHeader,(uint8_t*)RxData)!=HAL_OK)
    {
        Error_Handler();
    }
    if(HAL_FDCAN_ActivateNotification(hfdcan,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0)!=HAL_OK)
    {
        Error_Handler();
    }
}
//bno

typedef enum
{
    BNO055_DMA_NONE = 0,
    BNO055_DMA_EULER,
    BNO055_DMA_LIA
} BNO055_DmaMode_t;

volatile BNO055_DmaMode_t bno055_dma_mode = BNO055_DMA_NONE;

static void BNO055_WriteReg(uint8_t reg, uint8_t value)
{
    HAL_I2C_Mem_Write(&hi2c1,
                      BNO055_I2C_ADDR,
                      reg,
                      I2C_MEMADD_SIZE_8BIT,
                      &value,
                      1,
                      HAL_MAX_DELAY);
}

void BNO055_Init(void)
{
    HAL_Delay(700);
    BNO055_WriteReg(0x3D, 0x00);
    HAL_Delay(20);
    BNO055_WriteReg(0x3E, 0x00);
    HAL_Delay(10);
    BNO055_WriteReg(0x3F, 0x00);
    HAL_Delay(10);
    BNO055_WriteReg(0x3D, 0x0C);
    HAL_Delay(20);
}


void BNO055_ReadEuler_DMA(void)
{

    if (bno055_dma_busy)
        return;

    bno055_dma_busy = 1;
    bno055_dma_mode = BNO055_DMA_EULER;
    bno055_dma_tick = HAL_GetTick();

    if (HAL_I2C_Mem_Read_DMA(&hi2c1,
                             BNO055_I2C_ADDR,
                             BNO055_EULER_H_LSB,
                             I2C_MEMADD_SIZE_8BIT,
                             bno055_rx_buf,
                             6) != HAL_OK)
    {
        bno055_dma_busy = 0;
    }
}


void BNO055_ReadLIA_DMA(void)
{
    if (bno055_dma_busy)
        return;

    bno055_dma_busy = 1;
    bno055_dma_mode = BNO055_DMA_LIA;

    HAL_I2C_Mem_Read_DMA(&hi2c1,
                         BNO055_I2C_ADDR,
                         BNO055_LIA_X_LSB,
                         I2C_MEMADD_SIZE_8BIT,
                         lia_rx,
                         6);
}


//combinedcallaack
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc->Instance == ADC1)
    {
        newdata = 1;      // temperature ADC
    }
    else if (hadc->Instance == ADC2)
    {
        newdata2 = 1;     // current sensor ADC
    }

    else if (hadc->Instance == ADC3)
      {

      }

}

int _write(int fd, unsigned char *buf, int len) {
  if (fd == 1 || fd == 2) {                     // stdout or stderr ?
    HAL_UART_Transmit(&hlpuart1, buf, len, 999);  // Print to the UART
  }
  return len;
}
/* USER CODE END 0 */

float Get_PrimaryVoltage_DMA(void)
{
    float v_adc = (adc_dma_buffer * VREF) / ADC_MAX_COUNTS;
    float v_primary = (v_adc / VOUT_MAX) * PRIMARY_MAX_V;
    return v_primary;
}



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
  MX_DMA_Init();
  MX_FDCAN1_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_I2C3_Init();
  MX_ADC3_Init();
  MX_USART1_UART_Init();
  MX_SPI1_Init();
  MX_LPUART1_UART_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  //thermistorstartdma
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adcbuf, ADC_BUF_LEN);
    //currentsensorstartdma
    HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
     __HAL_LINKDMA(&hadc2, DMA_Handle, hdma_adc2);
     HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adcbuf2, ADC_BUF_LEN2);
     //rpmsensorstart
     HAL_TIM_IC_Start_DMA(&htim3, TIM_CHANNEL_2,(uint32_t*) ic_buf, CAPTURE_BUF_LEN);


  //calltempsensorbegin
 calibrate_midpoint();
  //calltempsensor end
  //voltagesensor

 HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED);
   HAL_Delay(10);
   HAL_ADC_Start_DMA(&hadc3, (uint32_t *)&adc_dma_buffer, 1);


//pnp rpm
   HAL_TIM_IC_Start_DMA(
       &htim3,
       TIM_CHANNEL_2,
       (uint32_t*)ic_buf,
       CAPTURE_BUF_LEN
   );

  if (HAL_FDCAN_Start(&hfdcan1)!=HAL_OK)
  {
      Error_Handler();
  }
  if(HAL_FDCAN_ActivateNotification(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0)!=HAL_OK)
  {
      Error_Handler();
  }

  TxHeader.Identifier =0x33;
  TxHeader.IdType =FDCAN_STANDARD_ID;
  TxHeader.DataLength =FDCAN_DLC_BYTES_16;
  TxHeader.ErrorStateIndicator =FDCAN_ESI_ACTIVE;
  TxHeader.BitRateSwitch =FDCAN_BRS_OFF;
  TxHeader.FDFormat =FDCAN_FD_CAN;
  TxHeader.TxEventFifoControl =FDCAN_NO_TX_EVENTS;
  TxHeader.MessageMarker=0;

  sd_mount();
  sd_append_file("File6.txt", "yes\n");
  sd_unmount();
  BNO055_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */


	  /* USER CODE END WHILE */
	  	  /* USER CODE END WHILE */
	  	  	  //thermistorcall

	  	  			  	  if(newdata){

	  	  			  	  	 	        tempconvert();
	  	  			  	  	 	        newdata=0;
	  	  			  	  	 	       }


	  	  			  	  //currentsensorconvert
	  	  			  	    if (newdata2)
	  	  			  	    {
	  	  			  	      currentfun();
	  	  			  	      newdata2 = 0;
	  	  			  	    }

	  	  			  	    //pnp rpm
	  	  			    if (HAL_GetTick() - last_edge_tick > RPM_TIMEOUT_MS)
	  	  			  	    {
	  	  			  	        rpm = 0.0f;
	  	  			  	    }



	  	  			 BNO055_ReadEuler_DMA();
	  	  				  HAL_Delay(10);

	  	  				    BNO055_ReadLIA_DMA();
	  	  				    HAL_Delay(10);

	  	  				live_buf[0] = rpm;
	  	  				live_buf[1] = temperature;
	  	  				live_buf[2] = current_filt;
	  	  				live_buf[3] = adc;


	  	  			  	  TxData[0] =rpm ;
	  	  			  	  TxData[1] = pitch_deg;
	  	  			  	  TxData[2] = roll_deg;
	  	  			  	  TxData[3] = temperature;
	  	  			  	  TxData[4] = 5;
	  	  			  	  TxData[5] = 6;
	  	  			  	  TxData[6] = 7;
	  	  			  	  TxData[7] = voltage;





	  	  			  	      if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0)
	  	  			  	      {
	  	  			  	          HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, (uint8_t *)TxData);
	  	  			  	      }
	  	  			  	      HAL_Delay(50);
	  	  			  //mlx
/*
	  	  			  	      static uint8_t  mlx_state = 0;
	  	  			  	      static uint32_t mlx_tick  = 0;

	  	  			  	      if (!mlx_dma_busy && (HAL_GetTick() - mlx_tick >= 500))
	  	  			  	      {
	  	  			  	          mlx_tick = HAL_GetTick();

	  	  			  	          if (mlx_state == 0)
	  	  			  	          {
	  	  			  	              MLX90614_ReadReg_DMA(MLX_REG_TA);
	  	  			  	              mlx_state = 1;
	  	  			  	          }
	  	  			  	          else
	  	  			  	          {
	  	  			  	              MLX90614_ReadReg_DMA(MLX_REG_TOBJ1);
	  	  			  	              mlx_state = 0;
	  	  			  	          }
	  	  			  	      }

	  	  			  	      if (mlx_dma_done)
	  	  			  	      {
	  	  			  	          mlx_dma_done = 0;
	  	  			  	          MLX90614_ProcessDMA();
	  	  			  	      }

*/
	  	  			  	      //voltagesensor
	  	  			  	adc=Get_PrimaryVoltage_DMA();
	  	  			  	      /*
	  	  			  	       *

	  	  			  	    if (newdata3)
	  	  			  	       {
	  	  			  	           newdata3 = 0;

	  	  			  	           uint32_t sum = 0;
	  	  			  	           for (uint16_t i = 0; i < ADC3_BUF_LEN; i++)
	  	  			  	           {
	  	  			  	               sum += adc3_buf[i];
	  	  			  	           }

	  	  			  	           float adc_avg = (float)sum / ADC3_BUF_LEN;

	  	  			  	           float adc_voltage = (adc_avg * ADC_REF_VOLT) / ADC_MAX_COUNTS;


	  	  			  	           float secondary_current = adc_voltage / LV20_RM_OHMS;
	  	  			  	           lv20_primary_voltage = secondary_current * LV20_KN_RATIO;
	  	  			  	       }
*/ char log_buffer[LOG_BUFFER_SIZE];

snprintf(log_buffer, LOG_BUFFER_SIZE,
         "%d,%d,%d,%u,%.2f\r\n",
         yaw_deg,
         roll_deg,
         pitch_deg,
         adc,
         rpm);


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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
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
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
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
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_VREFINT;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = ENABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.DMAContinuousRequests = ENABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = ENABLE;
  hadc2.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_16;
  hadc2.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_4;
  hadc2.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
  hadc2.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief ADC3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC3_Init(void)
{

  /* USER CODE BEGIN ADC3_Init 0 */

  /* USER CODE END ADC3_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC3_Init 1 */

  /* USER CODE END ADC3_Init 1 */

  /** Common config
  */
  hadc3.Instance = ADC3;
  hadc3.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc3.Init.Resolution = ADC_RESOLUTION_12B;
  hadc3.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc3.Init.GainCompensation = 0;
  hadc3.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc3.Init.LowPowerAutoWait = DISABLE;
  hadc3.Init.ContinuousConvMode = ENABLE;
  hadc3.Init.NbrOfConversion = 2;
  hadc3.Init.DiscontinuousConvMode = DISABLE;
  hadc3.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc3.Init.DMAContinuousRequests = ENABLE;
  hadc3.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc3.Init.OversamplingMode = ENABLE;
  hadc3.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_4;
  hadc3.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_2;
  hadc3.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
  hadc3.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
  if (HAL_ADC_Init(&hadc3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_VREFINT;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC3_Init 2 */

  /* USER CODE END ADC3_Init 2 */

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
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_FD_NO_BRS;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 8;
  hfdcan1.Init.NominalSyncJumpWidth = 5;
  hfdcan1.Init.NominalTimeSeg1 = 26;
  hfdcan1.Init.NominalTimeSeg2 = 5;
  hfdcan1.Init.DataPrescaler = 8;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 2;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00503D58;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  hi2c2.Init.Timing = 0x00503D58;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.Timing = 0x00503D58;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 115200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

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
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
   htim3.Init.Prescaler = 15;
   htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
   htim3.Init.Period = 65535;
   htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
   htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
   if (HAL_TIM_IC_Init(&htim3) != HAL_OK)
   {
     Error_Handler();
   }
   sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
   sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
   if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
   {
     Error_Handler();
   }
   sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
   sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
   sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
   sConfigIC.ICFilter = 0;
   if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
   {
     Error_Handler();
   }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
  /* DMA1_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);
  /* DMA1_Channel4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
  /* DMA1_Channel5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);
  /* DMA1_Channel6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);
  /* DMA1_Channel7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel7_IRQn);
  /* DMA2_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Channel1_IRQn);
  /* DMA2_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Channel2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Channel2_IRQn);
  /* DMA2_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Channel3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Channel3_IRQn);
  /* DMA2_Channel4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Channel4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Channel4_IRQn);
  /* DMA1_Channel8_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel8_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel8_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* Enable GPIO clocks */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  /* -------- SD CARD CS : PB6 (GPIO Output) -------- */
   GPIO_InitStruct.Pin = SD_CS_Pin;
   GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
   GPIO_InitStruct.Pull = GPIO_NOPULL;
   GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
   HAL_GPIO_Init(SD_CS_GPIO_Port, &GPIO_InitStruct);

  /* PA4 → TIM3_CH2 (PNP RPM sensor input) */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;

  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */
//bno



void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance != I2C1)
        return;

    if (bno055_dma_mode == BNO055_DMA_EULER)
    {
        yaw_deg   = (int16_t)((bno055_rx_buf[1] << 8) | bno055_rx_buf[0]) / 16;
        roll_deg  = (int16_t)((bno055_rx_buf[3] << 8) | bno055_rx_buf[2]) / 16;
        pitch_deg = (int16_t)((bno055_rx_buf[5] << 8) | bno055_rx_buf[4]) / 16;
    }
    else if (bno055_dma_mode == BNO055_DMA_LIA)
    {
        lia_x_raw = (int16_t)((lia_rx[1] << 8) | lia_rx[0]);
        lia_y_raw = (int16_t)((lia_rx[3] << 8) | lia_rx[2]);
        lia_z_raw = (int16_t)((lia_rx[5] << 8) | lia_rx[4]);


        lia_x_ms2 = lia_x_raw * 0.01f;
        lia_y_ms2 = lia_y_raw * 0.01f;
        lia_z_ms2 = lia_z_raw * 0.01f;
    }

    bno055_dma_mode = BNO055_DMA_NONE;
    bno055_dma_busy = 0;
}



//currentsensorcall
void calibrate_midpoint(void)
{
  float sum = 0.0f;

  for (int j = 0; j < CAL_SAMPLES; j++)
  {
    newdata2 = 0;
    while (!newdata2) {}
    uint32_t acc = 0;
    for (int i = 0; i < ADC_BUF_LEN2; i++)
    {
      acc += adcbuf2[i];
    }
    sum += (float)acc / ADC_BUF_LEN2;
    newdata2 = 0;
  }

  avgadc = sum / CAL_SAMPLES;
  midvolt = (avgadc / ADC_MAX) * ADC_REF;
}

void currentfun(void)
{
  uint32_t sum = 0;

  for (int i = 0; i < ADC_BUF_LEN2; i++)
  {
    sum += adcbuf2[i];
  }

  avgadc = (float)sum / ADC_BUF_LEN2;

  vmeas = (avgadc / ADC_MAX) * ADC_REF;

  current = (vmeas - midvolt) / SENSITIVITY;

  const float alpha = 0.05f;
  current_filt += alpha * (current - current_filt);
}

//rpm sensor
void HAL_TIM_IC_CaptureHalfCpltCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {

        Process_DMA_Captures(0, CAPTURE_BUF_LEN / 2);
    }
}

void HAL_TIM_IC_CaptureCpltCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {

        Process_DMA_Captures(CAPTURE_BUF_LEN / 2, CAPTURE_BUF_LEN);
    }
}
void Process_DMA_Captures(uint8_t start, uint8_t end)
{
    static uint16_t last_capture;
    static uint8_t first = 1;

    uint32_t sum_dt = 0;
    uint32_t edges = 0;

    for (uint8_t i = start; i < end; i++)
    {
        uint16_t now = ic_buf[i];

        if (first)
        {
            last_capture = now;
            first = 0;
            continue;
        }

        uint16_t dt = (uint16_t)(now - last_capture);
        last_capture = now;

        speed = rpm*pi*diameter;
        if (dt)
        {
            sum_dt += dt;
            edges++;
        }
    }

    if (edges)
    {
        float avg_ticks = (float)sum_dt / edges;
        rpm = 60.0f * 1e6f / (avg_ticks*2);
        last_edge_tick = HAL_GetTick();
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
