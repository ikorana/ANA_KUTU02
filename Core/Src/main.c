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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stm32g0xx_hal_gpio.h"
#include "usart1.h"
#include "dual_dali.h"
#include "cJSON.h"
#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define RX_BUFFER_SIZE 256
uint8_t uart1_rx_buffer[RX_BUFFER_SIZE];
uint8_t uart3_rx_buffer[RX_BUFFER_SIZE];
static uint8_t hat_error = 0x00;
volatile bool Late_Process_Flag=false, Start_Flag=false, Address_Flag=false;
volatile uint8_t Tus1_Flag=2, Tus1_Report=0;
volatile uint8_t Tus2_Flag=2, Tus2_Report=0;
volatile uint8_t Tus3_Flag=2, Tus3_Report=0;
volatile uint8_t Tus4_Flag=2, Tus4_Report=0;
volatile uint8_t Start_Counter=0;

typedef struct {
  uint8_t komut;
  uint32_t hexcom;
  uint8_t kanal;
  uint8_t bit;
  uint8_t scene;
  uint8_t value;
  uint8_t par1;
  uint8_t par2; 
  uint8_t par3;
} query_param_t;

static query_param_t query_param = {};
static bool query_flag = false;
static bool stm_status_flag = false;

DALI_t dali1;
DALI_t dali2;
DALI_t dali3;
uint8_t free_chn[65]={};



/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
IWDG_HandleTypeDef hiwdg;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim7;
TIM_HandleTypeDef htim14;
TIM_HandleTypeDef htim16;
TIM_HandleTypeDef htim17;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart3_rx;

/* USER CODE BEGIN PV */
void led_Test(void);
void relay_Test(void);
void Uart_Send_Test(void);
void anahtar_test(void);

void start_show(void);
HAL_StatusTypeDef ESP32_Send_NonBlocking(const char* json_data);
HAL_StatusTypeDef SPI_sendnow(const char *data);
HAL_StatusTypeDef SPI_send(const char *data);
void spi_printf(const char *fmt, ...);


uart_command_t uart_command= {};
volatile uint8_t ping_detected=0;
static volatile uint8_t pong_counter=0, pong_counter1=0;
volatile uint8_t pong_flag=0;
volatile uint8_t esp_ping=0;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_IWDG_Init(void);
static void MX_TIM14_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM16_Init(void);
static void MX_TIM17_Init(void);
static void MX_TIM7_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
  #define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif
PUTCHAR_PROTOTYPE {
    uint8_t temp = (uint8_t)ch;
    HAL_UART_Transmit(&huart1, &temp, 1, HAL_MAX_DELAY);
    return ch;
}

uint8_t is_channel_error(uint8_t hat_error, uint8_t chn) {
    // chn. biti izole et ve 0'dan büyük mü diye bak
    if (hat_error & (1 << chn)) {
        return 1; // Hata var
    } else {
        return 0; // Hata yok
    }
}

// Kapalı (is_on==false) kanallar hat hatasına dahil edilmez: kullanıcı bir
// DALI hattını kapattığında o hattın arızası artık raporlanmamalı.
uint8_t dali_active_mask(void)
{
    return (dali1.is_on?(1<<0):0) | (dali2.is_on?(1<<1):0) | (dali3.is_on?(1<<2):0);
}

void DaliErrorCallback(uint8_t chn, uint8_t err)
{

  if (err==3) {
                //printf("Package ERR:3 Kanal:%d\r\n",chn);
                //Hatalı paket var. Paketi attım
              }
  if (err==0 || err==1) {
      if (err) {
          hat_error |= (1 << (chn-1));
      } else {
          hat_error &= ~(1 << (chn-1));
      }
    uint8_t reported_error = hat_error & dali_active_mask();
    printf("{\"com\":\"hat_error\",\"data\":%d}\r\n",reported_error);
    if (reported_error>0) {
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin,1);
    } else {
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin,0);
    }
  }
  if (err==2) printf("Err=2 Buna bakacagız\r\n");
}

void DaliDataCallback(uint8_t chn, uint32_t rxdata, uint32_t txdata, uint8_t bit)
{  
  if (bit==24) {
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "com", "event");
    cJSON_AddNumberToObject(root, "data", rxdata);
    cJSON_AddNumberToObject(root, "kanal", chn);
    char *data = cJSON_PrintUnformatted(root);
    printf("%s&\r\n",data);
    free(data);
    cJSON_Delete(root);
  }
  if (bit==16) 
     printf("%04X %04X %s&\r\n",(unsigned int)rxdata,(unsigned int)txdata, (rxdata==txdata)?"OK":"ERROR");
  if (bit==8) printf("%02X&\r\n",(unsigned int)rxdata);
}

void Adress_Callback(uint8_t chn, uint32_t addr,uint8_t stat, uint8_t *Atanacak_Adres)
{
  if (stat==1) {
    uint8_t bos_adres = 0xFF;
    for (bos_adres=0;bos_adres<64;bos_adres++) {
       if (free_chn[bos_adres]==0) break;
    }
    
    if (Atanacak_Adres!=NULL) *Atanacak_Adres=bos_adres;
    if (bos_adres<64) {
       printf("{\"com\":\"log\",\"txt\":\"ADR : %06lX chn:%d stat:%d Atama >> %d\"}\r\n",(unsigned long int)addr,chn,stat,bos_adres);
       //printf("ADR : %06lX chn:%d stat:%d Atama:%d&\r\n",(unsigned long int)addr,chn,stat,bos_adres); 
       free_chn[bos_adres]=chn;
      }
  } else {
    if (stat==3) printf("{\"com\":\"log\",\"txt\":\"Adres Arama Başlatıldı\"}\r\n");
    if (stat==4) printf("{\"com\":\"log\",\"txt\":\"Adres Arama BITTI\"}\r\n");
    if (stat==0) printf("{\"com\":\"log\",\"txt\":\"Adresleme Başlatıldı\"}\r\n");
    if (stat==2) printf("{\"com\":\"log\",\"txt\":\"Adresleme BITTI\"}\r\n");
    if (stat==8) printf("{\"com\":\"log\",\"txt\":\"Atama Başarılı\"}\r\n");
    if (stat==9) printf("{\"com\":\"log\",\"txt\":\"ERROR : Atama YAPILAMADI\"}\r\n");
    printf("ADR : %06lX chn:%d stat:%d&\r\n",(unsigned long int)addr,chn,stat); 
  }
}





#include "command_process.cpp"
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
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_IWDG_Init();
  MX_TIM14_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM16_Init();
  MX_TIM17_Init();
  MX_TIM7_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */


  DALI_Timer_t Dali1_Timer = {&htim1,TIM_CHANNEL_4, HAL_TIM_ACTIVE_CHANNEL_4};    
  DALI_Pin_t Dali1_Rx = {DALI1_RX_GPIO_Port,DALI1_RX_Pin};
  DALI_Pin_t Dali1_Tx = {DALI1_TX_GPIO_Port,DALI1_TX_Pin};

  DALI_Timer_t Dali2_Timer = {&htim3,TIM_CHANNEL_1, HAL_TIM_ACTIVE_CHANNEL_1};    
  DALI_Pin_t Dali2_Rx = {DALI2_RX_GPIO_Port,DALI2_RX_Pin};
  DALI_Pin_t Dali2_Tx = {DALI2_TX_GPIO_Port,DALI2_TX_Pin};

  DALI_Timer_t Dali3_Timer = {&htim2,TIM_CHANNEL_1, HAL_TIM_ACTIVE_CHANNEL_1};    
  DALI_Pin_t Dali3_Rx = {DALI3_RX_GPIO_Port,DALI3_RX_Pin};
  DALI_Pin_t Dali3_Tx = {DALI3_TX_GPIO_Port,DALI3_TX_Pin};

  DALI_Pin_t Dali1_Led = {LED2_GPIO_Port,LED2_Pin};

  DALI_Init(&dali1, 
      1, 
      Dali1_Timer,
      &htim14, 
      Dali1_Rx,
      Dali1_Tx,
      USART1_IRQn
    );

  DALI_Set_IWDG(&hiwdg);     
  DALI_Set_DataCallback(&dali1,DaliDataCallback); 
  DALI_Set_ErrorCallback(&dali1,DaliErrorCallback);
  DALI_Set_LedPin(&dali1,&Dali1_Led);

  DALI_Init(&dali2, 
      2, 
      Dali2_Timer,
      &htim16, 
      Dali2_Rx,
      Dali2_Tx,
      USART1_IRQn
    );
    
  DALI_Set_DataCallback(&dali2,DaliDataCallback); 
  DALI_Set_ErrorCallback(&dali2,DaliErrorCallback); 
  DALI_Set_LedPin(&dali2,&Dali1_Led); 
  

  DALI_Init(&dali3, 
      3, 
      Dali3_Timer,
      &htim17, 
      Dali3_Rx,
      Dali3_Tx,
      USART1_IRQn
    );
    
  DALI_Set_DataCallback(&dali3,DaliDataCallback); 
  DALI_Set_ErrorCallback(&dali3,DaliErrorCallback); 
  DALI_Set_LedPin(&dali3,&Dali1_Led); 

  // DMA üzerinden veri alımını başlat
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart1_rx_buffer, sizeof(uart1_rx_buffer));
  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, uart3_rx_buffer, sizeof(uart3_rx_buffer));

  //DALI_ON(&dali1);

  //led_Test();
  //relay_Test(); 


  HAL_IWDG_Refresh(&hiwdg);
  
  //relay_Test(); 
  
  //Uart_Send_Test();
   

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  start_show();

  HAL_TIM_Base_Start_IT(&htim7);

  Start_Flag = true;

  // STM32 (yeniden) başladı: ESP32'ye haber ver ki kanal durumlarını
  // (stm_status içindeki kanal1/2/3) tekrar göndersin.
  printf("{\"com\":\"stm_boot\"}\r\n");

  /*
   const char data[100]="123456789012345#";
  while (1) {
    HAL_UART_Transmit(&huart3, (uint8_t*)data, (uint16_t)strlen(data), HAL_MAX_DELAY);
    HAL_Delay(20);
  } 
*/


  //relay_Test();
  // anahtar_test();
  

  while (1)
  {
    HAL_IWDG_Refresh(&hiwdg);
    if (pong_flag) {
      //espden ping alınamıyor espyi resetle
      if (esp_ping>0) {
        HAL_GPIO_WritePin(ESP_RESET_GPIO_Port, ESP_RESET_Pin,1);
        HAL_Delay(10);
        HAL_GPIO_WritePin(ESP_RESET_GPIO_Port, ESP_RESET_Pin,0);
      }
      pong_flag = 0;

    }
    if (ping_detected==1) {
      ping_detected = 0;
      HAL_GPIO_WritePin(PONG_GPIO_Port, PONG_Pin,0);
      HAL_GPIO_WritePin(LED3_GPIO_Port,LED3_Pin,1);
      pong_counter=0;
      HAL_Delay(2);
      HAL_GPIO_WritePin(PONG_GPIO_Port, PONG_Pin,1);
      HAL_GPIO_WritePin(LED3_GPIO_Port,LED3_Pin,0);
    }


    if (Tus1_Flag==1 && Tus1_Report==0) {
      printf("{\"com\":\"alarm\",\"sourge\":1, \"status\":1}\r\n");
      Tus1_Flag=2;
      Tus1_Report=1;
    }
    if (Tus1_Flag==0 && Tus1_Report==1) {
      printf("{\"com\":\"alarm\",\"sourge\":1, \"status\":0}\r\n");
      Tus1_Flag=2;
      Tus1_Report=0;
    }

    if (Tus2_Flag==1 && Tus2_Report==0) {
      printf("{\"com\":\"alarm\",\"sourge\":3, \"status\":1}\r\n");
      Tus2_Flag=2;
      Tus2_Report=1;
    }
    if (Tus2_Flag==0 && Tus2_Report==1) {
      printf("{\"com\":\"alarm\",\"sourge\":3, \"status\":0}\r\n");
      Tus2_Flag=2;
      Tus2_Report=0;
    }

    if (Tus3_Flag==1 && Tus3_Report==0) {
      printf("{\"com\":\"alarm\",\"sourge\":2, \"status\":1}\r\n");
      Tus3_Flag=2;
      Tus3_Report=1;
    }
    if (Tus3_Flag==0 && Tus3_Report==1) {
      printf("{\"com\":\"alarm\",\"sourge\":2, \"status\":0}\r\n");
      Tus3_Flag=2;
      Tus3_Report=0;
    }

    if (Tus4_Flag==1 && Tus4_Report==0) {
      printf("{\"com\":\"alarm\",\"sourge\":4, \"status\":1}\r\n");
      Tus4_Flag=2;
      Tus4_Report=1;
    }
    if (Tus4_Flag==0 && Tus4_Report==1) {
      printf("{\"com\":\"alarm\",\"sourge\":4, \"status\":0}\r\n");
      Tus4_Flag=2;
      Tus4_Report=0;
    }

    if (stm_status_flag) {
      stm_status_flag = false;
      printf("{\"com\":\"stm_status\"}\r\n");
    }
   

    if (query_flag) {
      query_flag = false;
      queryAndResponse();
    } 
    if (Late_Process_Flag) {
      Late_Process_Flag = false;
      hat_error = (dali1.hat_error_flag ? (1 << 0) : 0) |
              (dali2.hat_error_flag ? (1 << 1) : 0) |
              (dali3.hat_error_flag ? (1 << 2) : 0);
      printf("{\"com\":\"hat_error\",\"data\":%d}\r\n",hat_error & dali_active_mask());
    }
    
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 12;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_256;
  hiwdg.Init.Window = 4095;
  hiwdg.Init.Reload = 4095;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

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
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 47;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 5000;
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
  if (HAL_TIM_IC_Init(&htim1) != HAL_OK)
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
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 10;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 47;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 5000;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 10;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 47;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 5000;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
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
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 10;
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM7_Init(void)
{

  /* USER CODE BEGIN TIM7_Init 0 */

  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */

  /* USER CODE END TIM7_Init 1 */
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 4799;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 999;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */

}

/**
  * @brief TIM14 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM14_Init(void)
{

  /* USER CODE BEGIN TIM14_Init 0 */

  /* USER CODE END TIM14_Init 0 */

  /* USER CODE BEGIN TIM14_Init 1 */

  /* USER CODE END TIM14_Init 1 */
  htim14.Instance = TIM14;
  htim14.Init.Prescaler = 47;
  htim14.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim14.Init.Period = 50000;
  htim14.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim14.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim14) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM14_Init 2 */

  /* USER CODE END TIM14_Init 2 */

}

/**
  * @brief TIM16 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM16_Init(void)
{

  /* USER CODE BEGIN TIM16_Init 0 */

  /* USER CODE END TIM16_Init 0 */

  /* USER CODE BEGIN TIM16_Init 1 */

  /* USER CODE END TIM16_Init 1 */
  htim16.Instance = TIM16;
  htim16.Init.Prescaler = 47;
  htim16.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim16.Init.Period = 50000;
  htim16.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim16.Init.RepetitionCounter = 0;
  htim16.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim16) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM16_Init 2 */

  /* USER CODE END TIM16_Init 2 */

}

/**
  * @brief TIM17 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM17_Init(void)
{

  /* USER CODE BEGIN TIM17_Init 0 */

  /* USER CODE END TIM17_Init 0 */

  /* USER CODE BEGIN TIM17_Init 1 */

  /* USER CODE END TIM17_Init 1 */
  htim17.Instance = TIM17;
  htim17.Init.Prescaler = 47;
  htim17.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim17.Init.Period = 50000;
  htim17.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim17.Init.RepetitionCounter = 0;
  htim17.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim17) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM17_Init 2 */

  /* USER CODE END TIM17_Init 2 */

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
  huart1.Init.BaudRate = 460800;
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
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 28800;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_RS485Ex_Init(&huart3, UART_DE_POLARITY_HIGH, 0, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */


  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ROLE4_GPIO_Port, ROLE4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LED3_Pin|ESP_RESET_Pin|DALI2_TX_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PONG_GPIO_Port, PONG_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LED2_Pin|LED1_Pin|DALI1_TX_Pin|ROLE1_Pin
                          |ROLE2_Pin|ROLE3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DALI3_TX_GPIO_Port, DALI3_TX_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : ROLE4_Pin */
  GPIO_InitStruct.Pin = ROLE4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ROLE4_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LED3_Pin ESP_RESET_Pin */
  GPIO_InitStruct.Pin = LED3_Pin|ESP_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PONG_Pin */
  GPIO_InitStruct.Pin = PONG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(PONG_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PING_Pin */
  GPIO_InitStruct.Pin = PING_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(PING_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LED2_Pin LED1_Pin ROLE1_Pin ROLE2_Pin
                           ROLE3_Pin */
  GPIO_InitStruct.Pin = LED2_Pin|LED1_Pin|ROLE1_Pin|ROLE2_Pin
                          |ROLE3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : DALI1_TX_Pin */
  GPIO_InitStruct.Pin = DALI1_TX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(DALI1_TX_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DALI2_TX_Pin */
  GPIO_InitStruct.Pin = DALI2_TX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(DALI2_TX_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ANAHTAR3_Pin */
  GPIO_InitStruct.Pin = ANAHTAR3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ANAHTAR3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DALI3_TX_Pin */
  GPIO_InitStruct.Pin = DALI3_TX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(DALI3_TX_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ANAHTAR4_Pin ANAHTAR2_Pin */
  GPIO_InitStruct.Pin = ANAHTAR4_Pin|ANAHTAR2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : ANAHTAR1_Pin */
  GPIO_InitStruct.Pin = ANAHTAR1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(ANAHTAR1_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI4_15_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */



void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    //Uartta hata oluşur ve flaglar temizlenmez ise uart kilitlenir. 
    //Bu nedenle Uart4 de hata oluşursa bayrakları temizliyoruz
    if (huart->Instance == USART1) { 
        // 1. Hatayı temizle (ORE, FE, NE, PE gibi bayraklar)
        __HAL_UART_CLEAR_OREFLAG(huart); 
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        
        // 2. RX işlemini tekrar başlat
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart1_rx_buffer, sizeof(uart1_rx_buffer));
    }

    if (huart->Instance == USART3) { 
        // 1. Hatayı temizle (ORE, FE, NE, PE gibi bayraklar)
        __HAL_UART_CLEAR_OREFLAG(huart); 
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        
        // 2. RX işlemini tekrar başlat
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, uart3_rx_buffer, sizeof(uart3_rx_buffer));
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART1)
    {
        // Buffer içinde # karakterini ara
        uint8_t found = 0;
        for(uint16_t i = 0; i < Size; i++) {
            if(uart1_rx_buffer[i] == '#') { found = 1; break; }
                                           }
        if (found==1) {
          command_process((char *)uart1_rx_buffer);
        }   
        // 3. DMA'yı tekrar kur
        memset(uart1_rx_buffer, 0, sizeof(uart1_rx_buffer));
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart1_rx_buffer, sizeof(uart1_rx_buffer));
    }

    if (huart->Instance == USART3)
    {
        // Buffer içinde # karakterini ara
        uint8_t found = 0;
        for(uint16_t i = 0; i < Size; i++) {
            if(uart3_rx_buffer[i] == '#') { found = 1; break; }
                                           }
        if (found==1) {
          command_485process((char *)uart3_rx_buffer);
        }   
        // 3. DMA'yı tekrar kur
        memset(uart3_rx_buffer, 0, sizeof(uart3_rx_buffer));
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, uart3_rx_buffer, sizeof(uart3_rx_buffer));
    }
} 

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == PING_Pin) ping_detected=1;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {

  //HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin); 

  if (htim->Instance==TIM1) {
    dali1.capture_handle(&dali1, htim);  
  } else if (htim->Instance==TIM3) {
    dali2.capture_handle(&dali2, htim);  
  } else if (htim->Instance==TIM2) {
    dali3.capture_handle(&dali3, htim);  
  }   
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance==TIM1 || htim->Instance==TIM14) {
      dali1.timeout_handle(&dali1, htim); 
    } else if (htim->Instance==TIM3 || htim->Instance==TIM16)  {   
      dali2.timeout_handle(&dali2, htim); 
    } else if (htim->Instance==TIM2 || htim->Instance==TIM17)  {     
      dali3.timeout_handle(&dali3, htim); 
    } else if (htim->Instance == TIM7) {
      static uint8_t ledcounter=0;
      static uint8_t A1counter=0;
      static uint8_t A2counter=0;
      static uint8_t A3counter=0;
      static uint8_t A4counter=0;

      pong_counter++;
      if(pong_counter>100) {
        pong_counter=0;
        pong_flag=1;
      }

 
      //Anahtar 4 1. Klemenste
      if (HAL_GPIO_ReadPin(ANAHTAR4_GPIO_Port, ANAHTAR4_Pin) == GPIO_PIN_RESET)
      {
          if (++A1counter>2) {
            Tus1_Flag = 1;
          }
          
      } else {
         A1counter=0;
         Tus1_Flag = 0;
      } 

      if (HAL_GPIO_ReadPin(ANAHTAR2_GPIO_Port, ANAHTAR2_Pin) == GPIO_PIN_RESET)
      {
          if (++A2counter>2) {
            Tus2_Flag = 1;
          }
          
      } else {
         A2counter=0;
         Tus2_Flag = 0;
      } 

      if (HAL_GPIO_ReadPin(ANAHTAR3_GPIO_Port, ANAHTAR3_Pin) == GPIO_PIN_RESET)
      {
          if (++A3counter>2) {
            Tus3_Flag = 1;
          }
          
      } else {
         A3counter=0;
         Tus3_Flag = 0;
      } 
      
      

      if (HAL_GPIO_ReadPin(ANAHTAR1_GPIO_Port, ANAHTAR1_Pin) == GPIO_PIN_RESET)
      {
          if (++A4counter>2) {
            Tus4_Flag = 1;
          }
          
      } else {
         A4counter=0;
         Tus4_Flag = 0;
      } 

        // 1 saniyede bir yapılacak işlemler buraya
        if (++ledcounter>10)
        {
          // HAL_GPIO_TogglePin(LED3_GPIO_Port,LED3_Pin);
           if (Address_Flag) {
             HAL_GPIO_TogglePin(LED2_GPIO_Port,LED2_Pin);
           }
          if (Start_Flag) {
            if (++Start_Counter>10) {
              Start_Flag = false;
              Start_Counter = 0;
              Late_Process_Flag = true;
            }         
          }
          ledcounter = 0;
        }
    }

}

void anahtar_test(void)
{
  // Anahtarların önceki durumlarını takip etmek için statik değişkenler
  static GPIO_PinState prev_state1 = GPIO_PIN_SET;
  static GPIO_PinState prev_state2 = GPIO_PIN_SET;
  static GPIO_PinState prev_state3 = GPIO_PIN_SET;
  static GPIO_PinState prev_state4 = GPIO_PIN_SET;

  // Anahtarların mevcut durumlarını okumak için değişkenler
  GPIO_PinState current_state1, current_state2, current_state3, current_state4;

  while (1) {
    HAL_IWDG_Refresh(&hiwdg);
    // Anahtarların mevcut durumlarını oku (PULLUP olduğu için basıldığında RESET olur)
    current_state1 = HAL_GPIO_ReadPin(ANAHTAR1_GPIO_Port, ANAHTAR1_Pin);
    current_state2 = HAL_GPIO_ReadPin(ANAHTAR2_GPIO_Port, ANAHTAR2_Pin);
    current_state3 = HAL_GPIO_ReadPin(ANAHTAR3_GPIO_Port, ANAHTAR3_Pin);
    current_state4 = HAL_GPIO_ReadPin(ANAHTAR4_GPIO_Port, ANAHTAR4_Pin);

    // Herhangi bir anahtara yeni basıldıysa LED1'i toogle yap
    if ((current_state1 == GPIO_PIN_RESET && prev_state1 == GPIO_PIN_SET) ||
        (current_state2 == GPIO_PIN_RESET && prev_state2 == GPIO_PIN_SET) ||
        (current_state3 == GPIO_PIN_RESET && prev_state3 == GPIO_PIN_SET) ||
        (current_state4 == GPIO_PIN_RESET && prev_state4 == GPIO_PIN_SET))
    {
      HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
    }

    // Anahtarların mevcut durumunu sonraki döngü için kaydet
    prev_state1 = current_state1;
    prev_state2 = current_state2;
    prev_state3 = current_state3;
    prev_state4 = current_state4;

    HAL_Delay(50); // İşlemciyi yormamak için küçük bir gecikme
  }
}


void led_Test(void)
{
  for (int i=0;i<6;i++) {
    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
    HAL_Delay(200);
    HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
    HAL_Delay(200);
    HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);
    HAL_Delay(200);
  }
} 

void start_show(void)
{
  for (int i=0;i<4;i++) {
    HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);
    HAL_Delay(200);
  }
} 

void relay_Test(void)
{
  for (int i=0;i<4;i++) {
    HAL_GPIO_TogglePin(ROLE1_GPIO_Port, ROLE1_Pin);
    HAL_Delay(200);
    HAL_GPIO_TogglePin(ROLE2_GPIO_Port, ROLE2_Pin);
    HAL_Delay(200);
    HAL_GPIO_TogglePin(ROLE3_GPIO_Port, ROLE3_Pin);
    HAL_Delay(200);
    HAL_GPIO_TogglePin(ROLE4_GPIO_Port, ROLE4_Pin);
    HAL_Delay(200);
  }
}  

void Uart_Send_Test(void)
{
  char *msg = "0123456789\r\n";
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
  HAL_Delay(50);
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
  HAL_Delay(50);
  printf("Print ile gönderiliyor\r\n");
  HAL_Delay(50);
  printf("Print ile ikinci gönderim\r\n");
  HAL_Delay(50); 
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
