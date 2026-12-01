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
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ds3231.h"
#include "Sd_spi.h"
#include "ssd1306.h"
#include <stdio.h>
#include <string.h>
#include "link_proto.h"
#include "esp8266.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define NODE_ADDR         LINK_ADDR_LOGGER
#define LINK_RX_SIZE      256U       
#define LOG_EVERY_N       30U         
#define LINK_TIMEOUT_MS   7000U 
#define OLED_MODES        3U          /* 0 = humidity, 1 = temperature, 2 = NH3 */
#define BTN_DEBOUNCE_MS   200U

/* ---- Wi-Fi / server (ESP-01 on USART3: PB10 TX, PB11 RX) ---- */
#define WIFI_SSID        "SNR-CPE-930B"
#define WIFI_PASS        "dYTkkejPKmh6"

#define SERVER_HOST       "192.168.1.118"     /* plain HTTP, no TLS */
#define SERVER_PORT       3000
#define SERVER_PATH       "/api/measurements"

#define DEVICE_ID         "stm32-01"          /* must be unique per sensor on the map */
#define DEVICE_LAT_E4     539300L             /* latitude  53.9300, degrees x 10000 */
#define DEVICE_LON_E4     275900L             /* longitude 27.5900 */
#define HUM_THRESHOLD     80                  /* humidity alarm threshold, % */

#define NET_PERIOD_MS     10000U              /* POST period */
#define JSON_EXTRA_FIELDS 1                   /* 1 = also send "temperature" and "nh3"; set 0 if the server answers 400 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_rx;
DMA_HandleTypeDef hdma_spi1_tx;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
#define MOCK_RX_ENABLE  1   /* 1 = inject fake frames for bench tests, never for real operation */
#define MOCK_PERIOD_MS  2000U

#if MOCK_RX_ENABLE
/* $DHT,dst,src,seq,temp10,hum10,nh3*XX   (nh3 = 65535 -> "no data", shown as "--") */
static const char *mock_frames[] =
{
    "$DHT,2,1,1799,236,507,65535*68",
    "$DHT,2,1,1800,235,508,65535*6B",
    "$DHT,2,1,1801,235,507,0*65",
    "$DHT,2,1,1802,236,508,0*6A",
    "$DHT,2,1,1803,235,508,3*6B",
    "$DHT,2,1,1804,236,507,8*6B",
    "$DHT,2,1,1805,236,507,15*56",
    "$DHT,2,1,1806,236,507,42*57",
    "$DHT,2,1,1807,235,507,96*5C",
    "$DHT,2,1,1808,236,508,180*69",
    "$DHT,2,1,1809,235,507,250*6A",
    "$DHT,2,1,1810,235,507,310*67",
    "$DHT,2,1,1811,236,508,220*68",
    "$DHT,2,1,1812,236,507,120*67",
    "$DHT,2,1,1813,235,507,60*50",
    "$DHT,2,1,1814,235,507,20*53",
    "$DHT,2,1,1815,235,508,5*6A"
};

#define MOCK_FRAME_COUNT \
    (sizeof(mock_frames) / sizeof(mock_frames[0]))

static uint32_t mock_last_ms = 0;
static uint8_t mock_index = 0;
static uint8_t mock_started = 0;
#endif
		
extern volatile uint8_t sd_mounted;
static char csv_line[128];
static uint8_t dummy[512];  
extern volatile uint8_t sd_use_dma;
static uint8_t oled_ok = 0;

static volatile uint8_t  rx_ring[LINK_RX_SIZE];
static volatile uint16_t rx_head = 0, rx_tail = 0;
static volatile uint32_t rx_overflow = 0;
volatile uint32_t uart_err = 0;          /* FE/NE/ORE counted in USART1_IRQHandler */
 
static link_rx_t   link_rx;
static uint8_t     link_seen = 0, link_ok = 0;
static uint32_t    last_rx_ms = 0;
static uint16_t    last_seq = 0;
static uint8_t     log_cnt = 0;

/* OLED page switching with the B1 button */
static volatile uint8_t  btn_event = 0;      /* set in EXTI callback, handled in the main loop */
static volatile uint32_t btn_last_ms = 0;
static uint8_t   oled_mode = 0;              /* 0 = humidity, 1 = temperature, 2 = NH3 */

/* last received values, needed to redraw the OLED when the page changes */
static uint8_t   cur_valid = 0;
static int16_t   cur_temp10 = 0;
static uint16_t  cur_hum10 = 0;
static uint16_t  cur_nh3 = LINK_NH3_INVALID;

/* Wi-Fi / HTTP */
static uint8_t   wifi_up = 0;               /* 1 = joined the access point */
static uint8_t   net_fail = 0;              /* consecutive transport failures */
static uint32_t  net_last_ms = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Print(char *message)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)message, strlen(message), HAL_MAX_DELAY);
}

int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, HAL_MAX_DELAY);
    return len;
}

static uint32_t sd_bench(uint8_t use_dma, uint8_t *buf, uint32_t n)
{
    uint32_t total_us = 0;
    sd_use_dma = use_dma;

    for (uint32_t i = 0; i < n; i++)
    {
        uint16_t t0 = __HAL_TIM_GET_COUNTER(&htim2);
        if (sd_read_block(buf, 0) != 0)
            return 0;                                    
        total_us += (uint16_t)(__HAL_TIM_GET_COUNTER(&htim2) - t0);
    }
    return total_us / n;                                
}

static void sd_dma_test(void)
{
    static uint8_t buf_poll[512], buf_dma[512];
    char s[96];

    uint32_t us_poll = sd_bench(0, buf_poll, 20);
    uint32_t us_dma  = sd_bench(1, buf_dma, 20);
    sd_use_dma = 1;                                     

    if (us_poll == 0 || us_dma == 0)
    {
        Print("[TEST] read error\r\n");
        return;
    }

    snprintf(s, sizeof(s), "[TEST] 512 B, no DMA: %lu us\r\n", (unsigned long)us_poll);
    Print(s);
    snprintf(s, sizeof(s), "[TEST] 512 B, DMA   : %lu us\r\n", (unsigned long)us_dma);
    Print(s);
    snprintf(s, sizeof(s), "[TEST] speedup x%lu.%lu, data %s\r\n",
             (unsigned long)(us_poll * 10 / us_dma / 10),
             (unsigned long)(us_poll * 10 / us_dma % 10),
             memcmp(buf_poll, buf_dma, 512) == 0 ? "identical" : "DIFFERENT");
    Print(s);
}

/* Draws the current OLED page (oled_mode) from cur_* values.
   cur_valid == 0 (no link yet / sensor timeout) -> dashes. */
static void oled_show(void)
{
    char  val[16];
    char *title;

    if (!oled_ok)
        return;

    switch (oled_mode)
    {
    case 1:                                             /* temperature */
        title = "TEMP";
        if (cur_valid)
        {
            int tt = cur_temp10 < 0 ? -cur_temp10 : cur_temp10;
            snprintf(val, sizeof(val), "%s%d.%d C", cur_temp10 < 0 ? "-" : "", tt / 10, tt % 10);
        }
        else
            snprintf(val, sizeof(val), "--.- C");
        break;

    case 2:                                             /* NH3 */
        title = "NH3 PPM";
        if (cur_valid && cur_nh3 != LINK_NH3_INVALID)
            snprintf(val, sizeof(val), "%u", (unsigned)cur_nh3);
        else
            snprintf(val, sizeof(val), "--");
        break;

    default:                                            /* humidity */
        title = "HUMIDITY";
        if (cur_valid)
            snprintf(val, sizeof(val), "%d.%d %%", cur_hum10 / 10, cur_hum10 % 10);
        else
            snprintf(val, sizeof(val), "--.- %%");
        break;
    }

    SSD1306_Clear();
    SSD1306_DrawStringCentered(6,  title, 2);
    SSD1306_DrawStringCentered(34, val, 3);
    SSD1306_Update();
}

void Link_OnRxByte(uint8_t b)
{
    uint16_t next = (uint16_t)((rx_head + 1U) & (LINK_RX_SIZE - 1U));
    if (next != rx_tail) { rx_ring[rx_head] = b; rx_head = next; }
    else                 { rx_overflow++; }
}

static void handle_frame(const link_data_t *f, DS3231_Time_t rtc_time)
{
    char s[112];
    int hw = f->hum10 / 10, hd = f->hum10 % 10;
    int tt = f->temp10 < 0 ? -f->temp10 : f->temp10;
    const char *tsign = f->temp10 < 0 ? "-" : "";     
    int tw = tt / 10, td = tt % 10;

    /* NH3: "--" on the PC and an empty CSV field while the sensor has no valid value (warm-up) */
    char nh3_pc[12], nh3_csv[8];
    if (f->nh3 == LINK_NH3_INVALID)
    {
        strcpy(nh3_pc, "--");
        nh3_csv[0] = '\0';
    }
    else
    {
        snprintf(nh3_pc, sizeof(nh3_pc), "%u ppm", (unsigned)f->nh3);
        snprintf(nh3_csv, sizeof(nh3_csv), "%u", (unsigned)f->nh3);
    }
 
    if (link_seen && (uint16_t)(f->seq - last_seq) != 1U)
        Print("[LINK] frame(s) lost\r\n");
    link_seen = 1; link_ok = 1;
    last_seq = f->seq; last_rx_ms = HAL_GetTick();

    cur_temp10 = f->temp10;
    cur_hum10  = f->hum10;
    cur_nh3    = f->nh3;
    cur_valid  = 1;
    oled_show();
 
    snprintf(s, sizeof(s), "%02d.%02d.%04d %02d:%02d:%02d | Temp: %s%d.%d C, Hum: %d.%d %%, NH3: %s\r\n",
             rtc_time.date, rtc_time.month, rtc_time.year,
             rtc_time.hours, rtc_time.minutes, rtc_time.seconds,
             tsign, tw, td, hw, hd, nh3_pc);
    Print(s);
 
    if (++log_cnt >= LOG_EVERY_N)
    {
        log_cnt = 0;
        if (!sd_mounted)
            Print("  [SD] no card\r\n");
        else
        {
            /* date;time;temp;hum;nh3 */
            snprintf(csv_line, sizeof(csv_line), "%02d.%02d.%04d;%02d:%02d:%02d;%s%d.%d;%d.%d;%s\r\n",
                     rtc_time.date, rtc_time.month, rtc_time.year,
                     rtc_time.hours, rtc_time.minutes, rtc_time.seconds,
                     tsign, tw, td, hw, hd, nh3_csv);
						if (sd_append_file("log.csv", csv_line) != 0) 
						{ 
								Print("  [SD] write failed\r\n"); 
								sd_unmount(); 
						}
						else
						{
							Print("  [SD] saved\r\n"); 
						}
        }
    }
}

#if MOCK_RX_ENABLE

static void mock_receive_frame(void)
{
    const char *p = mock_frames[mock_index];

    while (*p)
    {
        Link_OnRxByte((uint8_t)*p);
        p++;
    }

    Link_OnRxByte('\r');
    Link_OnRxByte('\n');

    mock_index++;

    if (mock_index >= MOCK_FRAME_COUNT)
        mock_index = 0;
}

#endif

/* Everything that must keep running while the program waits for the ESP-01
   (a Wi-Fi join takes up to ~20 s, an HTTP POST a few seconds):
   B1 page switch, RS-485 frame processing, sensor timeout. */
static void app_poll(void)
{
    static uint8_t busy = 0;
    if (busy) return;
    busy = 1;

    /* B1: next OLED page (humidity -> temperature -> NH3 -> humidity ...) */
    if (btn_event)
    {
        btn_event = 0;
        oled_mode = (uint8_t)((oled_mode + 1U) % OLED_MODES);
        oled_show();
    }

    while (rx_tail != rx_head)
    {
        DS3231_Time_t rtc_time;
        uint8_t b = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) & (LINK_RX_SIZE - 1U));

        link_data_t f;
        link_result_t r = link_rx_feed(&link_rx, b, &f);
        if (r == LINK_FRAME)
        {
            if (DS3231_ReadTime(&rtc_time))
                handle_frame(&f, rtc_time);
            else
                Print("[RTC] read error\r\n");
        }
        else if (r == LINK_BAD)
        {
            Print("[LINK] bad frame\r\n");
        }
    }

    uint8_t now_ok = link_seen && ((uint32_t)(HAL_GetTick() - last_rx_ms) < LINK_TIMEOUT_MS);
    if (link_ok && !now_ok)
    {
        Print("[LINK] sensor timeout\r\n");
        cur_valid = 0;
        oled_show();                 /* dashes on the current page */
    }
    link_ok = now_ok;

    busy = 0;
}

/* Overrides the weak hook in esp8266.c: called from every ESP wait loop */
void ESP_Yield(void)
{
    app_poll();
}

/* ------------------------------ Wi-Fi / HTTP ------------------------------ */

static const char *status_text(esp_status_t s)
{
    switch (s)
    {
        case ESP_OK:          return "OK";
        case ESP_ERR_TIMEOUT: return "TIMEOUT (no reply)";
        case ESP_ERR_FAIL:    return "FAIL / ERROR from module";
        default:              return "HTTP reply is not 2xx";
    }
}

static void wifi_connect(void)
{
    Print("[NET] connecting to Wi-Fi...\r\n");
    esp_status_t s = ESP_WifiConnect(WIFI_SSID, WIFI_PASS);

    if (s == ESP_OK)
    {
        wifi_up = 1;
        net_fail = 0;
        Print("[NET] Wi-Fi connected\r\n");
        return;
    }

    wifi_up = 0;
    switch (ESP_WifiError())
    {
        case 1:  Print("[NET] Wi-Fi: connection timeout\r\n"); break;
        case 2:  Print("[NET] Wi-Fi: WRONG PASSWORD\r\n"); break;
        case 3:  Print("[NET] Wi-Fi: network NOT FOUND (ESP8266 works only in 2.4 GHz)\r\n"); break;
        case 4:  Print("[NET] Wi-Fi: connection failed\r\n"); break;
        default: Print("[NET] Wi-Fi: no reply from module\r\n"); break;
    }
}

/* JSON without float (it would pull the printf float support in):
   {"device_id":"stm32-01","lat":53.9300,"lon":27.5900,"humidity":50.7,"threshold":80,
    "temperature":23.6,"nh3":42}      nh3 is null while the sensor has no valid value */
static int build_json(char *buf, size_t size)
{
    long lat = DEVICE_LAT_E4, lon = DEVICE_LON_E4;
    const char *ls = (lat < 0) ? "-" : "";
    const char *os = (lon < 0) ? "-" : "";
    if (lat < 0) lat = -lat;
    if (lon < 0) lon = -lon;

    int n = snprintf(buf, size,
                     "{\"device_id\":\"%s\",\"lat\":%s%ld.%04ld,\"lon\":%s%ld.%04ld,"
                     "\"humidity\":%d.%d,\"threshold\":%d",
                     DEVICE_ID,
                     ls, lat / 10000, lat % 10000,
                     os, lon / 10000, lon % 10000,
                     cur_hum10 / 10, cur_hum10 % 10,
                     HUM_THRESHOLD);
    if (n < 0 || (size_t)n >= size) return -1;

#if JSON_EXTRA_FIELDS
    {
        int tt = cur_temp10 < 0 ? -cur_temp10 : cur_temp10;
        char nh3[8];
        if (cur_nh3 == LINK_NH3_INVALID) strcpy(nh3, "null");
        else                             snprintf(nh3, sizeof(nh3), "%u", (unsigned)cur_nh3);

        int m = snprintf(buf + n, size - (size_t)n, ",\"temperature\":%s%d.%d,\"nh3\":%s",
                         cur_temp10 < 0 ? "-" : "", tt / 10, tt % 10, nh3);
        if (m < 0 || (size_t)m >= size - (size_t)n) return -1;
        n += m;
    }
#endif

    if ((size_t)n + 2U > size) return -1;           /* room for '}' and the terminator */
    buf[n++] = '}';
    buf[n] = '\0';
    return n;
}

/* Called from the main loop: every NET_PERIOD_MS either (re)connects to Wi-Fi or POSTs the last values */
static void net_task(void)
{
    if ((uint32_t)(HAL_GetTick() - net_last_ms) < NET_PERIOD_MS)
        return;
    net_last_ms = HAL_GetTick();

    if (!wifi_up)
    {
        wifi_connect();
        return;
    }

    if (!cur_valid)
    {
        Print("[NET] no sensor data, skip\r\n");
        return;
    }

    char json[200];
    char m[64];
    int code = 0;

    if (build_json(json, sizeof(json)) <= 0)
    {
        Print("[NET] JSON does not fit the buffer\r\n");
        return;
    }

    esp_status_t s = ESP_HttpPost(SERVER_HOST, SERVER_PORT, SERVER_PATH, json, &code);
    snprintf(m, sizeof(m), "[NET] POST: %s, HTTP %d\r\n", status_text(s), code);
    Print(m);

    if (s == ESP_OK || s == ESP_ERR_HTTP)
    {
        net_fail = 0;                         /* the server answered, the transport works */
    }
    else if (++net_fail >= 3U)
    {
        Print("[NET] 3 failures in a row, will rejoin Wi-Fi\r\n");
        wifi_up = 0;
        net_fail = 0;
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
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_FATFS_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
	HAL_TIM_Base_Start(&htim2);
	/* RS-485 receive: USART1 RXNE interrupt (NVIC priority is set in HAL_UART_MspInit) */
	__HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);
	
	if (DS3231_Init() != HAL_OK)
	{
			Print("[RTC] initialization failed\r\n");
	}
	else
	{
    Print("[RTC] initialized\r\n");
	}
	
	oled_ok = (SSD1306_Init() == HAL_OK);
	if (!oled_ok) 
			Print("OLED not found\r\n");
	else
			oled_show();                 /* page 0 (humidity), dashes until the first frame */
	
  if (sd_mount() != 0)
      Print("SD mount FAILED\r\n");
  else
      sd_dma_test();
	
	link_rx_init(&link_rx, NODE_ADDR);
	
	Print("System ready.\r\n");

	/* ESP-01: the module is optional, logging works without it */
	HAL_NVIC_SetPriority(USART3_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(USART3_IRQn);
	ESP_Init();
	HAL_Delay(500);
	if (ESP_Reset() == ESP_OK)
		Print("[NET] ESP-01 ready\r\n");
	else
		Print("[NET] ESP-01 does not answer (check wiring/power), will retry\r\n");
	net_last_ms = HAL_GetTick() - NET_PERIOD_MS;     /* first Wi-Fi attempt right in the main loop */
	//DS3231_Time_t init_time = {10, 31, 20, 4, 22, 10, 2026};  
	//DS3231_SetTime(&init_time);
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
while (1)
{
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	#if MOCK_RX_ENABLE

    if (!mock_started ||
        (uint32_t)(HAL_GetTick() - mock_last_ms) >= MOCK_PERIOD_MS)
    {
        mock_last_ms = HAL_GetTick();
        mock_started = 1;

        mock_receive_frame();
    }

#endif

    app_poll();                      /* B1, RS-485 frames, sensor timeout */

    /* link diagnostics: print only when a counter changed */
    {
        static uint32_t d_ovf = 0, d_err = 0;
        uint32_t o = rx_overflow, e = uart_err;
        if (o != d_ovf || e != d_err)
        {
            char ds[56];
            d_ovf = o; d_err = e;
            snprintf(ds, sizeof(ds), "[LINK] rx overflow=%lu, uart err=%lu\r\n",
                     (unsigned long)o, (unsigned long)e);
            Print(ds);
        }
    }

    /* ===== HOT-SWAP ===== */
		static uint32_t last_sd_check = 0;

		if ((uint32_t)(HAL_GetTick() - last_sd_check) >= 10000U)
		{
				last_sd_check = HAL_GetTick();

				if (sd_mounted)
				{
						if (sd_read_block(dummy, 0) != 0)
						{
								Print("[SD] card removed\r\n");
								sd_unmount();
						}
				}
				else
				{
						Print("[SD] trying to mount card...\r\n");

						if (sd_mount() == 0)
						{
								Print("[SD] card mounted successfully\r\n");
						}
						else
						{
								Print("[SD] mount failed, retrying...\r\n");
						}
				}
		}

    net_task();                      /* Wi-Fi + HTTP POST every NET_PERIOD_MS */

    HAL_Delay(10);
  /* USER CODE END 3 */
}}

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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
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
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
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

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 63;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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
  if (HAL_UART_Init(&huart1) != HAL_OK)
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
  huart2.Init.BaudRate = 115200;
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
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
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
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
  /* DMA1_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SD_CS_Pin */
  GPIO_InitStruct.Pin = SD_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SD_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PB12 */
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
  /* B1 (blue button, PC13): falling-edge EXTI. EXTI15_10 is already enabled above.
     If B1 is set to GPIO_EXTI13 in CubeMX this block is redundant but harmless. */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == B1_Pin)
    {
        uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - btn_last_ms) >= BTN_DEBOUNCE_MS)   /* contact bounce filter */
        {
            btn_last_ms = now;
            btn_event = 1;              /* the OLED is redrawn in the main loop, not in the ISR */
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
