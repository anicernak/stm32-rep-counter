/* USER CODE BEGIN Header */
/**
 * @file main.c
 * @brief Gym rep counter: counts bicep curls with the on-board accelerometer.
 * @author Annamaria Cernakova 2026
 *
 * Built on the PBLShield course template (ETH Zurich) by Philipp Schilk, 2023.
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define REP_HIGH 4000 // y above this = arm is up => count a rep 
#define REP_LOW 0 // y below this = arm is down => ready for the next rep

#define BLOCK_SIZE 100 // values per period: 100 values x 10 ms = 1 second
#define SLEEP_AFTER_MS 10000 // go to sleep after 10 s without a rep

// for method B
#define B_WINDOW 10 // moving average over the last 10 samples (= 100 ms)
#define B_DROP 4000 // a peak counts once the smoothed signal has fallen 4000 below it

// for the accuracy test
#define TEST_TARGET_REPS 10 // test with 10 curls per set, then compare count A and B 
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

DFSDM_Filter_HandleTypeDef hdfsdm1_filter0;
DFSDM_Filter_HandleTypeDef hdfsdm1_filter1;
DFSDM_Channel_HandleTypeDef hdfsdm1_channel3;
DFSDM_Channel_HandleTypeDef hdfsdm1_channel4;
DMA_HandleTypeDef hdma_dfsdm1_flt0;
DMA_HandleTypeDef hdma_dfsdm1_flt1;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi2;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI2_Init(void);
static void MX_UART4_Init(void);
static void MX_DFSDM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// writes one value into one IMU register.
static void imu_write(uint8_t reg, uint8_t value) {
  // byte 0 = register address, first bit read/write (0 = write); byte 1 = value to write 
  uint8_t data[2] = {reg, value};   

  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET); // CS low: "start"
  HAL_SPI_Transmit(&hspi2, data, 2, 100); // send both bytes
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET); // CS high: "done"
}

// Reads one IMU register (used to check that the IMU answers).
static uint8_t imu_read_reg(uint8_t reg) {
  uint8_t addr = reg | 0x80;    // first bit = 1 for "read" 
  uint8_t value = 0;
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
  HAL_SPI_Transmit(&hspi2, &addr, 1, 100);
  HAL_SPI_Receive(&hspi2, &value, 1, 100);
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  return value;
}

// Reads the newest XYZ acceleration from the IMU.
static void imu_read_xyz(int16_t *x, int16_t *y, int16_t *z) {
  uint8_t addr = 0x28 | 0x80; // 0x80: "read", starting at register 0x28
  uint8_t raw[6]; // space for the 6 bytes (2 bytes per axis) that the IMU will send back 

  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
  HAL_SPI_Transmit(&hspi2, &addr, 1, 100);
  HAL_SPI_Receive(&hspi2, raw, 6, 100);
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

  // y is the wanted direction for counting reps 
  *z = (int16_t)((raw[1] << 8) | raw[0]); // 0x28-0x29 = Z 
  *y = (int16_t)((raw[3] << 8) | raw[2]); // 0x2A-0x2B = Y
  *x = (int16_t)((raw[5] << 8) | raw[4]); // 0x2C-0x2D = X
}

// Sends 12 red bits + 12 green bits to the LED matrix.
static void matrix_write(uint32_t red, uint32_t green) {
  uint8_t buf[3] = {
    red >> 4,
    ((red & 0xF) << 4) | (green >> 8), 
    green & 0xFF 
  };
  HAL_SPI_Transmit(&hspi2, buf, 3, 100);   // shift the 24 bits into the chips

  HAL_GPIO_WritePin(MATRIX_RCK_GPIO_Port, MATRIX_RCK_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(MATRIX_RCK_GPIO_Port, MATRIX_RCK_Pin, GPIO_PIN_RESET);
}

// Shows the rep count as a bar: 1-12 green, 13-24 red added on top (=orange).
static void show_count(int count) {
  uint32_t green = 0;
  uint32_t red = 0;

  if (count > 24) {
    count = 24; // only 24 steps fit into the matrix 
  }

  if (count <= 12) {
    green = (1u << count) - 1; // 'count' green LEDs on
  } else {
    green = 0xFFF; // all 12 green on
    red = (1u << (count - 12)) - 1; // plus (count-12) red
  }

  matrix_write(red, green);
}

// Method A: threshold
static int a_arm_up = 0; // 0 = arm is down, 1 = arm is up

static int method_a(int16_t y) {
  if (a_arm_up == 0 && y > REP_HIGH) {
    a_arm_up = 1; // arm was down and just went up -> one rep
    return 1;
  } else if (a_arm_up == 1 && y < REP_LOW) {
    a_arm_up = 0; // arm came back down -> ready for the next rep
  }
  return 0;
}

// Method B: peak detection and averaging 
static int16_t b_buffer[B_WINDOW]; // the last 10 y values saved in the buffer 
static int     b_index = 0; 
static int     b_filled = 0;
static int32_t b_sum = 0;

static int     b_looking_for_peak = 1;
static int32_t b_max = -100000; 
static int32_t b_min = 100000; 

static int method_b(int16_t y) {
  // 1. Moving the average 
  b_sum = b_sum - b_buffer[b_index]; 
  b_buffer[b_index] = y; 
  b_sum = b_sum + y;
  b_index = b_index + 1;
  if (b_index == B_WINDOW) {
    b_index = 0; 
  }
  if (b_filled < B_WINDOW) {
    b_filled = b_filled + 1;
    return 0;
  }
  int32_t smooth = b_sum / B_WINDOW;

  // 2. detect the Peak 
  if (b_looking_for_peak == 1) {
    if (smooth > b_max) {
      b_max = smooth;
    }
    if (smooth < b_max - B_DROP) {
      b_looking_for_peak = 0;
      b_min = smooth;
      return 1;
    }
  } else {
    if (smooth < b_min) {
      b_min = smooth;
    }
    if (smooth > b_min + B_DROP) {
      b_looking_for_peak = 1;
      b_max = smooth;
    }
  }
  return 0;
}


// debug: called when the board wakes up from sleep, makes sure A and B forget old data => no phantom rep 
static void reset_methods(void) {
  a_arm_up = 0;

  for (int i = 0; i < B_WINDOW; i++) {
    b_buffer[i] = 0;
  }
  b_index = 0;
  b_filled = 0;
  b_sum = 0;

  b_looking_for_peak = 1;
  b_max = -100000;
  b_min = 100000;
}

// Accuracy test: do 10 curls per set and compare what A and B counted with expected behavior. Keep track over the whole sesh
static int test_sets = 0;
static int test_err_a_total = 0;
static int test_err_b_total = 0;
static int test_exact_a = 0;
static int test_exact_b = 0;

// Accuracy: 100% = no error
static int accuracy_percent(int abs_error, int true_reps) {
  int p = 100 - (100 * abs_error) / true_reps;
  if (p < 0) {
    p = 0;
  }
  return p;
}

// Called at the end of every set with what A and B counted.
static void accuracy_report(int count_a, int count_b) {
  int err_a = count_a - TEST_TARGET_REPS;
  int err_b = count_b - TEST_TARGET_REPS;
  int abs_a = (err_a < 0) ? -err_a : err_a;
  int abs_b = (err_b < 0) ? -err_b : err_b;

  test_sets = test_sets + 1;
  test_err_a_total = test_err_a_total + abs_a;
  test_err_b_total = test_err_b_total + abs_b;
  if (err_a == 0) { test_exact_a = test_exact_a + 1; }
  if (err_b == 0) { test_exact_b = test_exact_b + 1; }

  int true_total = test_sets * TEST_TARGET_REPS;

  printf("--- Accuracy test, set %d (true reps: %d) ---\r\n", test_sets, TEST_TARGET_REPS);
  printf("A: counted %d, error %+d -> %d%%\r\n", count_a, err_a,
         accuracy_percent(abs_a, TEST_TARGET_REPS));
  printf("B: counted %d, error %+d -> %d%%\r\n", count_b, err_b,
         accuracy_percent(abs_b, TEST_TARGET_REPS));
  printf("All %d sets (%d reps): A %d%% (%d/%d sets exact), B %d%% (%d/%d sets exact)\r\n",
         test_sets, true_total,
         accuracy_percent(test_err_a_total, true_total), test_exact_a, test_sets,
         accuracy_percent(test_err_b_total, true_total), test_exact_b, test_sets);
}

// runs when left button is pressed (EXTI line 0 interrupt).
void EXTI0_IRQHandler(void) {
  HAL_GPIO_EXTI_IRQHandler(BTN_L_Pin); // clears the interrupt flag so it will not trigger again immediately 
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

  HAL_Delay(100);

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  MX_SPI2_Init();
  MX_UART4_Init();
  MX_DFSDM1_Init();
  /* USER CODE BEGIN 2 */
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET); // start with CS high
  HAL_Delay(10);

  // Reset the IMU to its default settings. The board's RESET button doesn't reset the IMU,
  // so it may still have old settings from an earlier program.
  imu_write(0x12, 0x01); //reset: back to default settings 
  HAL_Delay(10);
  imu_write(0x18, 0x00); // debug: make sure the high pass filter is off

  imu_write(0x12, 0x44);
  imu_write(0x17, 0x01); // range is +- 4g so it can measure up to 4x gravitiy => enough for a curl 
  imu_write(0x10, 0x06); // accelerometer is on, 120 values per second 
  HAL_Delay(20);

  printf("t_ms,x,y,z\r\n"); // header line

  int rep_count = 0; // reps for A
  int rep_count_b = 0; // reps for B
  int16_t basket[BLOCK_SIZE];
  int basket_count = 0;
  show_count(0); // initially the LEDs should be off (no left over from previous programs)

  // Switch on the cycle counter 
  // DWT = Data Watchpoint and Trace unit
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0; // start counting at 0
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk; // switch the cycle counter on
  printf("CPU clock: %lu Hz\r\n", SystemCoreClock);

  // left button: trigger an interrupt when pressed (wake up from sleep)
  GPIO_InitTypeDef btn = {0};
  btn.Pin = BTN_L_Pin;
  btn.Mode = GPIO_MODE_IT_FALLING;
  btn.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BTN_L_GPIO_Port, &btn);
  HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_DBGMCU_EnableDBGStopMode(); // keep the debugger connection alive while sleeping
  uint32_t last_rep_time = HAL_GetTick();

  printf("Ready - start your curls!\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t next = HAL_GetTick(); // when is the next sample due? 
  while (1) {

    if (HAL_GetTick() >= next) {
      next += 10; // 10ms period            

      int16_t x, y, z;
      imu_read_xyz(&x, &y, &z);

      // put the new value into the basket
      basket[basket_count] = y; // only the y value is needed for the reps 
      basket_count = basket_count + 1;

      // basket full = 1 second of data -> process the whole period
      if (basket_count == BLOCK_SIZE) {
        // both methods on 100 new values
        // ---- Method A: time it ----
        int new_a = 0;
        uint32_t start = DWT->CYCCNT; // stopwatch start
        for (int i = 0; i < BLOCK_SIZE; i++) {
          if (method_a(basket[i]) == 1) { 
            new_a = new_a + 1;
          }
        }
        uint32_t cycles_a = DWT->CYCCNT - start; // stopwatch stop

        // ---- Method B: time it ----
        int new_b = 0;
        start = DWT->CYCCNT;
        for (int i = 0; i < BLOCK_SIZE; i++) {
          if (method_b(basket[i]) == 1) {
            new_b = new_b + 1;
          }
        }
        uint32_t cycles_b = DWT->CYCCNT - start;

        // print the results after timing 
        if (new_a > 0) {
          rep_count = rep_count + new_a;
          printf("A: REP %d\r\n", rep_count);
        }
        if (new_b > 0) {
          rep_count_b = rep_count_b + new_b;
          printf("B: REP %d\r\n", rep_count_b);
          show_count(rep_count_b); // LEDs show the count of method B
        }
        //printf("cycles per period: A = %lu, B = %lu\r\n", cycles_a, cycles_b);

        basket_count = 0; 

        if (new_a > 0 || new_b > 0) {
          last_rep_time = HAL_GetTick(); // remember when the last rep happened
        }

        // no rep for 10 s -> sleep until left button is pressed
        if (HAL_GetTick() - last_rep_time > SLEEP_AFTER_MS) {
          printf("Set finished: A = %d reps, B = %d reps\r\n", rep_count, rep_count_b);
          if (rep_count > 0 || rep_count_b > 0) { // skip "empty" sets (woke up, did nothing)
            accuracy_report(rep_count, rep_count_b); // test how accurate the two methods were 
          }
          printf("No reps for 10 s -> sleep. Press LEFT to start a new set.\r\n");
          HAL_Delay(5);
          matrix_write(0, 0); // all LEDs off

          HAL_SuspendTick(); // stop the 1 ms timer interrupt
          HAL_PWREx_EnterSTOP2Mode(PWR_STOPENTRY_WFI); // sleep until left button is pressed 
          SystemClock_Config(); // reconfigue the clock after waking up from STOP2 mode 
          HAL_ResumeTick();

          printf("Woke up - new set!\r\n");
          // reset two start new set
          rep_count = 0;
          rep_count_b = 0;
          reset_methods(); // A and B forget the old set (no phantom rep)
          show_count(0); // all LEDs off
          last_rep_time = HAL_GetTick(); // restart the 10 s timer, otherwise it is still the board falls asleep again soon
        }
      }

      //printf("%lu,%d,%d,%d\r\n", HAL_GetTick(), x, y, z);
    }
  } 
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
} 
  /* USER CODE END 3 */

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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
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
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV6;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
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
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief DFSDM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DFSDM1_Init(void)
{

  /* USER CODE BEGIN DFSDM1_Init 0 */

  /* USER CODE END DFSDM1_Init 0 */

  /* USER CODE BEGIN DFSDM1_Init 1 */

  /* USER CODE END DFSDM1_Init 1 */
  hdfsdm1_filter0.Instance = DFSDM1_Filter0;
  hdfsdm1_filter0.Init.RegularParam.Trigger = DFSDM_FILTER_SW_TRIGGER;
  hdfsdm1_filter0.Init.RegularParam.FastMode = ENABLE;
  hdfsdm1_filter0.Init.RegularParam.DmaMode = ENABLE;
  hdfsdm1_filter0.Init.FilterParam.SincOrder = DFSDM_FILTER_SINC4_ORDER;
  hdfsdm1_filter0.Init.FilterParam.Oversampling = 38;
  hdfsdm1_filter0.Init.FilterParam.IntOversampling = 4;
  if (HAL_DFSDM_FilterInit(&hdfsdm1_filter0) != HAL_OK)
  {
    Error_Handler();
  }
  hdfsdm1_filter1.Instance = DFSDM1_Filter1;
  hdfsdm1_filter1.Init.RegularParam.Trigger = DFSDM_FILTER_SW_TRIGGER;
  hdfsdm1_filter1.Init.RegularParam.FastMode = ENABLE;
  hdfsdm1_filter1.Init.RegularParam.DmaMode = ENABLE;
  hdfsdm1_filter1.Init.FilterParam.SincOrder = DFSDM_FILTER_SINC4_ORDER;
  hdfsdm1_filter1.Init.FilterParam.Oversampling = 38;
  hdfsdm1_filter1.Init.FilterParam.IntOversampling = 4;
  if (HAL_DFSDM_FilterInit(&hdfsdm1_filter1) != HAL_OK)
  {
    Error_Handler();
  }
  hdfsdm1_channel3.Instance = DFSDM1_Channel3;
  hdfsdm1_channel3.Init.OutputClock.Activation = ENABLE;
  hdfsdm1_channel3.Init.OutputClock.Selection = DFSDM_CHANNEL_OUTPUT_CLOCK_SYSTEM;
  hdfsdm1_channel3.Init.OutputClock.Divider = 40;
  hdfsdm1_channel3.Init.Input.Multiplexer = DFSDM_CHANNEL_EXTERNAL_INPUTS;
  hdfsdm1_channel3.Init.Input.DataPacking = DFSDM_CHANNEL_STANDARD_MODE;
  hdfsdm1_channel3.Init.Input.Pins = DFSDM_CHANNEL_FOLLOWING_CHANNEL_PINS;
  hdfsdm1_channel3.Init.SerialInterface.Type = DFSDM_CHANNEL_SPI_RISING;
  hdfsdm1_channel3.Init.SerialInterface.SpiClock = DFSDM_CHANNEL_SPI_CLOCK_INTERNAL;
  hdfsdm1_channel3.Init.Awd.FilterOrder = DFSDM_CHANNEL_FASTSINC_ORDER;
  hdfsdm1_channel3.Init.Awd.Oversampling = 1;
  hdfsdm1_channel3.Init.Offset = 0;
  hdfsdm1_channel3.Init.RightBitShift = 0x08;
  if (HAL_DFSDM_ChannelInit(&hdfsdm1_channel3) != HAL_OK)
  {
    Error_Handler();
  }
  hdfsdm1_channel4.Instance = DFSDM1_Channel4;
  hdfsdm1_channel4.Init.OutputClock.Activation = ENABLE;
  hdfsdm1_channel4.Init.OutputClock.Selection = DFSDM_CHANNEL_OUTPUT_CLOCK_SYSTEM;
  hdfsdm1_channel4.Init.OutputClock.Divider = 40;
  hdfsdm1_channel4.Init.Input.Multiplexer = DFSDM_CHANNEL_EXTERNAL_INPUTS;
  hdfsdm1_channel4.Init.Input.DataPacking = DFSDM_CHANNEL_STANDARD_MODE;
  hdfsdm1_channel4.Init.Input.Pins = DFSDM_CHANNEL_SAME_CHANNEL_PINS;
  hdfsdm1_channel4.Init.SerialInterface.Type = DFSDM_CHANNEL_SPI_FALLING;
  hdfsdm1_channel4.Init.SerialInterface.SpiClock = DFSDM_CHANNEL_SPI_CLOCK_INTERNAL;
  hdfsdm1_channel4.Init.Awd.FilterOrder = DFSDM_CHANNEL_FASTSINC_ORDER;
  hdfsdm1_channel4.Init.Awd.Oversampling = 1;
  hdfsdm1_channel4.Init.Offset = 0;
  hdfsdm1_channel4.Init.RightBitShift = 0x08;
  if (HAL_DFSDM_ChannelInit(&hdfsdm1_channel4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DFSDM_FilterConfigRegChannel(&hdfsdm1_filter0, DFSDM_CHANNEL_3, DFSDM_CONTINUOUS_CONV_ON) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DFSDM_FilterConfigRegChannel(&hdfsdm1_filter1, DFSDM_CHANNEL_4, DFSDM_CONTINUOUS_CONV_ON) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DFSDM1_Init 2 */

  /* USER CODE END DFSDM1_Init 2 */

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
  hi2c1.Init.Timing = 0x10909CEC;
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
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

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
  huart4.Init.BaudRate = 921600 ;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_EVEN;
  huart4.Init.Mode = UART_MODE_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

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
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
  /* DMA1_Channel5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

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
  HAL_GPIO_WritePin(GPIOB, MATRIX_RCK_Pin|IMU_CS_Pin|WIFI_nRST_Pin|LED_1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, WIFI_AM_1_Pin|LED_2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : BTN_UP_Pin BTN_R_Pin BTN_DOWN_Pin */
  GPIO_InitStruct.Pin = BTN_UP_Pin|BTN_R_Pin|BTN_DOWN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : BTN_ENTER_Pin */
  GPIO_InitStruct.Pin = BTN_ENTER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BTN_ENTER_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BTN_L_Pin */
  GPIO_InitStruct.Pin = BTN_L_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BTN_L_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : MATRIX_RCK_Pin IMU_CS_Pin WIFI_nRST_Pin LED_1_Pin */
  GPIO_InitStruct.Pin = MATRIX_RCK_Pin|IMU_CS_Pin|WIFI_nRST_Pin|LED_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : WIFI_AM_1_Pin LED_2_Pin */
  GPIO_InitStruct.Pin = WIFI_AM_1_Pin|LED_2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : WIFI_AM_0_Pin */
  GPIO_InitStruct.Pin = WIFI_AM_0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(WIFI_AM_0_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
int _write(int file, char *ptr, int len) {
  (void)file;

  HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, 10 * len);

  return len;
}

int __io_putchar(int ch) {
  uint8_t buf = ch;
  HAL_UART_Transmit(&huart2, &buf, 1, 100);
  return 0;
}

int __io_getchar(void) {
  uint8_t buf;
  HAL_UART_Receive(&huart2, &buf, 1, HAL_MAX_DELAY);
  return buf;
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
  while (1) {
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
