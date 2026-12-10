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
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PULSES_PER_MM   640    //every 1mm send 0.5ms chirp
#define TARGET_DISTANCE 240    //Total travel distance (mm)                  
#define TARGET_PULSES   (PULSES_PER_MM * TARGET_DISTANCE)   
#define STEPS_PER_PING  640

volatile uint32_t step_count = 0;
volatile uint32_t total_steps = 0;
volatile uint8_t motor_running = 0;

#define CHIRP_STEPS 20 // Duration 0.5 ms (20 cycles)
uint32_t chirp_arr_lut[CHIRP_STEPS];
#define ADC_RX_LEN 512
uint16_t adc_rx_buffer[ADC_RX_LEN];

uint16_t debug_plot_buffer[ADC_RX_LEN];
volatile uint8_t adc_sample_ready = 0;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
extern DMA_HandleTypeDef hdma_usart2_tx;
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;

#pragma pack(push, 1) // 確保結構體以 1-byte 對齊，無編譯器填充空隙
typedef struct {
    uint16_t header;                    // 0xAA55
    uint16_t ping_index;                // 當前 Ping 計數 (第幾 mm)
    uint16_t adc_data[ADC_RX_LEN];      // 512 點 ADC 數據
    uint16_t tail;                      // 0x55AA
} SAS_Packet_t;
#pragma pack(pop)

SAS_Packet_t tx_packet;
volatile uint16_t current_ping_index = 0;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
//Transmitting chirp
void Generate_Chirp_LUT_TIM2(void) {
    float f_start = 38000.0f;
    float f_end   = 42000.0f;
    float clk     = 170000000.0f; // 170 MHz

    for (int i = 0; i < CHIRP_STEPS; i++) {
        float f = f_start + (f_end - f_start) * i / (CHIRP_STEPS - 1);
        chirp_arr_lut[i] = (uint32_t)((clk / f) + 0.5f) - 1;
    }
}

void Chirp_DMA_Complete_Callback(DMA_HandleTypeDef *hdma) {
    __HAL_TIM_DISABLE_DMA(&htim2, TIM_DMA_UPDATE);
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
}

void Transmit_Chirp_And_Listen(void) {
    if (!motor_running) return;

    // 1. Start ADC to receive (TIM3 + DMA)
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_rx_buffer, ADC_RX_LEN);
    HAL_TIM_Base_Start(&htim3);

    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
    __HAL_TIM_DISABLE_DMA(&htim2, TIM_DMA_UPDATE);
    __HAL_TIM_SET_COUNTER(&htim2, 0);              
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);


    HAL_DMA_Start_IT(htim2.hdma[TIM_DMA_ID_UPDATE], (uint32_t)chirp_arr_lut, (uint32_t)&(TIM2->ARR), CHIRP_STEPS);
    htim2.hdma[TIM_DMA_ID_UPDATE]->XferCpltCallback = Chirp_DMA_Complete_Callback;
    __HAL_TIM_ENABLE_DMA(&htim2, TIM_DMA_UPDATE);

    // 2. Start TIM2 PWM to send Chirp
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);

}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
    if (hadc->Instance == ADC1) {
        
        HAL_TIM_Base_Stop(&htim3);
        HAL_ADC_Stop_DMA(&hadc1);

        memcpy(debug_plot_buffer, adc_rx_buffer, sizeof(adc_rx_buffer));
        adc_sample_ready = 1;

    }
}


// interrupt： count+1 for every PWM impulse (TIM1 for motor)
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        if (motor_running) {
            step_count++;
            total_steps++;

            if (step_count >= STEPS_PER_PING) {
                step_count = 0;
                Transmit_Chirp_And_Listen(); // every 1 mm
            }
        }
       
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
  MX_ADC2_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  /*
  BspCOMInit.BaudRate   = 2000000;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }
  */


  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  //htim2.hdma[TIM_DMA_ID_CC1]->XferCpltCallback = Chirp_DMA_Complete_Callback;
  Generate_Chirp_LUT_TIM2();
  step_count = 0;
  total_steps = 0;
  motor_running = 1;
  
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);    // set: toward motor, reset: away from motor
  __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  
  
  char msg[] = "HELLO_STM32\r\n";
  while (1)
  {

  /* Test UART communication
    HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);
    HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_8);
    HAL_Delay(500);                        
*/
    

    
    if (adc_sample_ready) {
        adc_sample_ready = 0;
        //HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_8); 

        // add package
        tx_packet.header = 0xAA55;
        tx_packet.ping_index = current_ping_index++;
        memcpy(tx_packet.adc_data, debug_plot_buffer, sizeof(debug_plot_buffer));
        tx_packet.tail = 0x55AA;
        
        // Send the received data (512 Sample, 1024 Bytes) to PC through USART2 DMA 
        if (huart2.gState == HAL_UART_STATE_READY) {
            HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_8); 
            HAL_UART_Transmit_DMA(&huart2, (uint8_t*)&tx_packet, sizeof(SAS_Packet_t)); //ADC_RX_LEN * sizeof(uint16_t));
        }
    }

    if (motor_running && (total_steps >= TARGET_PULSES)) {
            // stop the motor when arrive
            HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);  //PA9
            __HAL_TIM_DISABLE_IT(&htim1, TIM_IT_UPDATE);
            motor_running = 0;
            // 強制關閉超音波發射，防止殘留輸出
            HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
            __HAL_TIM_DISABLE_DMA(&htim2, TIM_DMA_UPDATE);
            //HAL_TIM_Base_Stop(&htim3);
            //HAL_ADC_Stop_DMA(&hadc1);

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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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

/**
  * @}
  */

/**
  * @}
  */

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
