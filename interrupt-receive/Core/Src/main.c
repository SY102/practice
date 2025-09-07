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
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "NRF24.h"
#include "NRF24_conf.h"
#include "stdio.h"
#include "string.h"
#include "stdlib.h"
#include "NRF24_reg_addresses.h"
#include <math.h>
#include <stdbool.h>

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

/* USER CODE BEGIN PV */
const int ADC_NEU = 2047;
const int ADC_DEAD_ZONE = 100;
#define ROTATION_CONST 0.5f
#define RX_TIMEOUT_MS     100     // 무수신 시 정지
#define PRINT_INTERVAL_MS 50      // 테라텀 줄당 출력 주기(ms)

volatile uint32_t exti_hits = 0;
volatile uint8_t nrf_irq_flag = 0;
static uint32_t last_rx_ms = 0;
uint32_t last_rawX = 0, last_rawY = 0, last_rawZ = 0;
static uint8_t  pwm_active = 0;   // ★ 지금 PWM을 내보내는 중인가

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t rx_address[5] = {0xE7, 0xE7, 0xE7, 0xE7, 0xE7};

static void PWM_StartNeutral(void);
static void PWM_StopAll(void);
static inline float clampf(float x,float a,float b);
static void nrf24_irq_service(void);
static void nrf24_receiver_setup(void);

extern UART_HandleTypeDef huart2;
extern TIM_HandleTypeDef htim1;
extern SPI_HandleTypeDef hspi1;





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
  MX_USART2_UART_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  nrf24_init();
  nrf24_receiver_setup();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */



	  if (nrf_irq_flag) {
	          nrf_irq_flag = 0;
	          nrf24_irq_service();   // 패킷이 없으면 아무 일도 안 하고 돌아옴
	  }

	  if (pwm_active) {
	          uint32_t now = HAL_GetTick();
	          if ((now - last_rx_ms) > RX_TIMEOUT_MS) {
	              PWM_StopAll();  // ★ 타이머 PWM을 완전히 중지


	                 }

	          }
	    HAL_Delay(1);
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

static inline float clampf(float x,float a,float b){
    return x<a?a:(x>b?b:x);
}

float NormalizeADC(int32_t delta){
    if(abs(delta) < ADC_DEAD_ZONE){
        return 0.0f;
    } else {
        return (float)delta / (float)ADC_NEU;
    }
}

uint32_t ToPWMus(float v){
    if(v > 1.0f) v = 1.0f;
    else if(v < -1.0f) v = -1.0f;
    return (uint32_t)((v + 1.0f) * 500.0f + 1000.0f);
}


void KiwiDrive(float vx, float vy, float omega){
    float Rw = -ROTATION_CONST * omega;

    float Mtop = vx + Rw;
    float Mbl = 0.866f*vy - 0.5f*vx + Rw;
    float Mbr = -0.866f*vy - 0.5f*vx + Rw;

    float maxM = fmaxf(fabsf(Mtop), fmaxf(fabsf(Mbl), fabsf(Mbr)));
    if (maxM > 1.0f) {
        Mtop /= maxM;
        Mbl  /= maxM;
        Mbr  /= maxM;
    }

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ToPWMus(Mtop)); // PA9
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, ToPWMus(Mbl));  // PA10
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, ToPWMus(Mbr));  // PA11
}

void DebugUART(uint32_t rawX, uint32_t rawY, uint32_t rawZ){
    char buf[128];
    uint32_t pwm1 = __HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_2);
    uint32_t pwm2 = __HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_3);
    uint32_t pwm3 = __HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_4);

    int len = snprintf(buf, sizeof(buf),
            "rawX:%4lu PWM_top:%4lu | rawY:%4lu PWM_bl:%4lu | rawZ:%4lu PWM_br:%4lu\r\n",
            (unsigned long)rawX, (unsigned long)pwm1,
            (unsigned long)rawY, (unsigned long)pwm2,
            (unsigned long)rawZ, (unsigned long)pwm3);
    HAL_UART_Transmit(&huart2, (uint8_t*)buf, len, HAL_MAX_DELAY);
}

void debug_dump_settings(void)                   //주소 확인용
{
    uint8_t ch  = nrf24_r_reg(RF_CH,      1);    // RF 채널 번호
    uint8_t pw  = nrf24_r_reg(RX_PW_P0,   1);    // 파이프0 수신 페이로드 크기
    uint8_t addr[5];


    csn_low();
    {
        uint8_t cmd = R_REGISTER | RX_ADDR_P0;
        HAL_SPI_Transmit(&hspi1, &cmd,     1, 100);
        HAL_SPI_Receive (&hspi1, addr,     5, 100);
    }
    csn_high();


    printf("=== NRF24 DEBUG ===\r\n");
    printf(" RF_CH       = %u\r\n",      ch);
    printf(" RX_PW_P0    = %u bytes\r\n", pw);
    printf(" RX_ADDR_P0  = %02X %02X %02X %02X %02X\r\n",
           addr[0], addr[1], addr[2], addr[3], addr[4]);
    printf("==================\r\n");
}

int32_t Set_PWM_Duty(uint32_t adc_value)
{
    int32_t us;                                                    // VESC로 보낼 마이크로초 펄스 값


    if (abs((int)adc_value - ADC_NEU) < ADC_DEAD_ZONE) {           //데드존 처리
        us = 1500;
    } else {
        us = (int)(((float)adc_value / 4095.0f) * 1000.0f + 1000.0f);


        if (us < 1000) us = 1000;                                  //매핑 후 범위 클램핑 (1000~2000 사이로 유지)
        if (us > 2000) us = 2000;
    }

                                                                   // TIM1의 채널1 (PA8)의 듀티비 업데이트

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)us);

    return us;
}

void nrf24_receiver_setup(void)
{

    nrf24_defaults();                               //레지스터 기본값으로 리셋
    HAL_Delay(5);                                   //전원, spi안정화 대기(최소 4.5ms이상 필요)
    nrf24_stop_listen();

    nrf24_pwr_up();
    HAL_Delay(5);


    nrf24_set_channel(40);
                       //무선 채널 40설정
    nrf24_auto_ack_all(disable);
    nrf24_dpl(disable);

    nrf24_set_payload_size(6);
    nrf24_rx_mode();


    uint8_t cfg = nrf24_r_reg(CONFIG, 1);
    cfg &= ~((1<<6) | (1<<5) | (1<<4));
    nrf24_w_reg(CONFIG, &cfg, 1);

    nrf24_open_rx_pipe(0, rx_address);
    nrf24_listen();
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_4);
}



int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart2, (uint8_t*)&ch, 1, HAL_MAX_DELAY);
    return ch;
}


bool try_receive_nrf24(uint32_t *rawX, uint32_t *rawY, uint32_t *rawZ)
{
    if (!nrf24_data_available()) return false;

    uint8_t buf[6];
    nrf24_receive(buf, 6);

    *rawX = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
    *rawY = (uint16_t)buf[2] | ((uint16_t)buf[3] << 8);
    *rawZ = (uint16_t)buf[4] | ((uint16_t)buf[5] << 8);

    nrf24_clear_rx_dr();
    return true;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if (GPIO_Pin == GPIO_PIN_4) {
	        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_4);
	        exti_hits++;            // ★ 카운트
	        nrf_irq_flag = 1;        // ISR은 가볍게: 플래그만 세움
    }
}

static void nrf24_irq_service(void)
{
    nrf24_stop_listen();

     uint8_t st = nrf24_r_reg(STATUS, 1);

     if (st & (1<<6)) { // RX_DR
         // ★★★ while 루프를 제거하고 무조건 한 번만 읽습니다. ★★★
         uint8_t b[6];
         nrf24_receive(b, 6);

         last_rawX = (uint16_t)b[0] | ((uint16_t)b[1] << 8);
         last_rawY = (uint16_t)b[2] | ((uint16_t)b[3] << 8);
         last_rawZ = (uint16_t)b[4] | ((uint16_t)b[5] << 8);

         if (!pwm_active) PWM_StartNeutral();

         float vx = NormalizeADC((int32_t)last_rawX - ADC_NEU);
         float vy = NormalizeADC((int32_t)last_rawY - ADC_NEU);
         float om = NormalizeADC((int32_t)last_rawZ - ADC_NEU);

         KiwiDrive(vx, vy, om);
         last_rx_ms = HAL_GetTick();

         DebugUART(last_rawX, last_rawY, last_rawZ);

         // STATUS 클리어(IRQ 해제)
         nrf24_clear_rx_dr();
     }

     if (st & (1<<5)) nrf24_clear_tx_ds();
     if (st & (1<<4)) { nrf24_clear_max_rt(); nrf24_flush_tx(); }

     nrf24_listen();
}

static void PWM_StartNeutral(void)
{
    // 첫 패킷을 받기 전까지는 PWM을 시작하지 않았음.
    // 유효 패킷을 받았을 때만 시작.
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 1500);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 1500);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 1500);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    pwm_active = 1;
}

static void PWM_StopAll(void)
{
    // 핀을 완전히 조용하게: PWM 정지
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_4);
    pwm_active = 0;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
	__disable_irq();

  /* User can add his own implementation to report the HAL error return state */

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
