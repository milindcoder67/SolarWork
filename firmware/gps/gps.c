/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gps.c
  * @brief   GPS driver (UART DMA based)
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
#include "gps.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define GPS_DMA_BUF_SIZE   256
#define GPS_LINE_BUF_SIZE  128
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static UART_HandleTypeDef *gpsUart;

static uint8_t  gpsDmaBuf[GPS_DMA_BUF_SIZE];
static uint16_t gpsDmaOldPos;

static uint8_t gpsLine[GPS_LINE_BUF_SIZE];
static uint8_t gpsLineIdx;

static gps_t gpsData;
static uint8_t gpsNewData;

extern UART_HandleTypeDef huart1;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
static void GPS_ProcessLine(char *line);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void GPS_Init(UART_HandleTypeDef *huart)
{
  gpsUart = huart;
  gpsDmaOldPos = 0U;
  gpsLineIdx = 0U;
  gpsNewData = 0U;

  HAL_UART_Receive_DMA(gpsUart, gpsDmaBuf, GPS_DMA_BUF_SIZE);
}

void GPS_Task(void)
{
  uint16_t dmaPos =
    GPS_DMA_BUF_SIZE - __HAL_DMA_GET_COUNTER(gpsUart->hdmarx);

  while (gpsDmaOldPos != dmaPos)
  {
    uint8_t b = gpsDmaBuf[gpsDmaOldPos++];
    if (gpsDmaOldPos >= GPS_DMA_BUF_SIZE)
      gpsDmaOldPos = 0U;

    if (b == '\n')
    {
      gpsLine[gpsLineIdx] = '\0';
      GPS_ProcessLine((char *)gpsLine);
      gpsLineIdx = 0U;
    }
    else if (b != '\r')
    {
      if (gpsLineIdx < GPS_LINE_BUF_SIZE - 1U)
        gpsLine[gpsLineIdx++] = b;
      else
        gpsLineIdx = 0U;
    }
  }
}

uint8_t GPS_GetData(gps_t *out)
{
  if (!gpsNewData)
    return 0U;

  *out = gpsData;
  gpsNewData = 0U;
  return 1U;
}

static void GPS_ProcessLine(char *line)
{
  int i = 0, k;

  if (strncmp(line, "$GNRMC", 6) != 0 &&
      strncmp(line, "$GPRMC", 6) != 0)
    return;

  while (line[i] != ',' && line[i]) i++; i++;

  k = 0;
  while (line[i] != ',' && line[i] && k < 15)
    gpsData.time[k++] = line[i++];
  gpsData.time[k] = '\0'; i++;

  gpsData.status = line[i];
  while (line[i] != ',' && line[i]) i++; i++;

  k = 0;
  while (line[i] != ',' && line[i] && k < 15)
    gpsData.lat[k++] = line[i++];
  gpsData.lat[k] = '\0'; i++;

  gpsData.latHem = line[i];
  while (line[i] != ',' && line[i]) i++; i++;

  k = 0;
  while (line[i] != ',' && line[i] && k < 15)
    gpsData.lon[k++] = line[i++];
  gpsData.lon[k] = '\0'; i++;

  gpsData.lonHem = line[i];
  while (line[i] != ',' && line[i]) i++; i++;

  k = 0;
  while (line[i] != ',' && line[i] && k < 15)
    gpsData.speed[k++] = line[i++];
  gpsData.speed[k] = '\0';

  while (line[i] != ',' && line[i]) i++; i++;

  k = 0;
  while (line[i] != ',' && line[i] && k < 7)
    gpsData.date[k++] = line[i++];
  gpsData.date[k] = '\0';

  gpsNewData = 1U;
}

/* ---- GPS configuration commands ---- */

static const char PMTK_SET_NMEA[] =
"$PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0*28\r\n";

static const char PMTK_FIX_3HZ[] =
"$PMTK300,333,0,0,0,0*2E\r\n";

static const char PMTK_NMEA_3HZ[] =
"$PMTK220,333*2D\r\n";

void GPS_Setup3Hz(void)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)PMTK_SET_NMEA,
                    strlen(PMTK_SET_NMEA), HAL_MAX_DELAY);
  HAL_Delay(100);

  HAL_UART_Transmit(&huart1, (uint8_t *)PMTK_FIX_3HZ,
                    strlen(PMTK_FIX_3HZ), HAL_MAX_DELAY);
  HAL_Delay(100);

  HAL_UART_Transmit(&huart1, (uint8_t *)PMTK_NMEA_3HZ,
                    strlen(PMTK_NMEA_3HZ), HAL_MAX_DELAY);
}
/* USER CODE END 0 */
