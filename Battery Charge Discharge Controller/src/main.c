#include "main.h"
#include "lcd_hd44780.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/* ================== Peripheral Handles ================== */

ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart1;   // GUI (USART1)
UART_HandleTypeDef huart2;   // Load Tester (USART2)

/* ================== System Types ================== */

typedef enum {
    MODE_IDLE = 0,

    MODE_SINGLE_CHARGE,       // Manual: charge until OVP(Vmax) then stop
    MODE_SINGLE_DISCHARGE,    // Manual: discharge until LVP(Vmin) then stop

    MODE_AUTO_CYCLE           // Auto: charge->discharge cycles
} SystemMode_t;

typedef enum {
    PHASE_IDLE = 0,
    PHASE_CHARGING,
    PHASE_DISCHARGING,
    PHASE_FINAL_CHARGE
} CyclePhase_t;

/* ================== Default Parameters ================== */

static float g_ovp_vmax = 4.2f;   // Used as Vmax for charge decisions
static float g_lvp_vmin = 3.0f;   // Used as Vmin for discharge decisions

/* Load Tester parameters */
static float g_load_current_A = 0.5f;  // "-" command
static float g_ocp_A          = 1.5f;  // "$" command
static float g_opp_W          = 0.0f;  // "^" command
static float g_oah_Ah         = 0.0f;  // "&" command
static char  g_ohp_time[16]   = "0";   // "(" command payload kept as string

/* Cycle control */
static uint32_t g_cycle_target = 0;    // "A<num>#"
static uint32_t g_cycle_count  = 0;    // Counted on each full discharge to LVP

/* State machine */
static SystemMode_t g_mode  = MODE_IDLE;
static CyclePhase_t g_phase = PHASE_IDLE;

/* Latest measured battery voltage (ADC CH1) */
static float g_last_vbat = 0.0f;

/* Load Tester ON/OFF latch */
static uint8_t g_load_on = 0;

/* ================== GUI UART1 Command Parser ================== */

typedef enum {
    CMD_NONE = 0,

    CMD_LOAD_I,     // -num#
    CMD_LVP,        // +num#
    CMD_OVP,        // @num#
    CMD_OCP,        // $num#
    CMD_OPP,        // ^num#
    CMD_OAH,        // &num#
    CMD_OHP,        // (num#
    CMD_CYCLES      // A<num>#
} CmdType_t;

static CmdType_t g_cmd_type = CMD_NONE;
static char      g_cmd_buffer[32];
static uint8_t   g_cmd_index = 0;

/* ================== Prototypes ================== */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
void Error_Handler(void);

/* Helpers */
static void ProcessCommand(CmdType_t type, const char *payload);
static void UpdateStateMachine(float vbat);

static void SetChargeLED(uint8_t on);
static void SetDischargeLED(uint8_t on);
static void ApplyIdleOutputs(void);

/* Load Tester helpers */
static void LoadTester_SendLine(const char *s);
static void LoadTester_SendStart(void);
static void LoadTester_SetLoad(uint8_t on);
static void LoadTester_SendAllCurrentParams(void);

/* ================== main ================== */

int main(void)
{
    uint32_t adc_raw_ch1 = 0, adc_raw_ch2 = 0, adc_raw_ch3 = 0;
    float    v1 = 0.0f, v2 = 0.0f, tempC = 0.0f;

    uint8_t  rx_byte   = 0;
    uint32_t last_tick = 0;

    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_ADC1_Init();
    MX_USART1_UART_Init();   // GUI
    MX_USART2_UART_Init();   // Load Tester

    HAL_Delay(50);
    LCD_Init();
    LCD_Clear();

    /* Enable Load Tester UART link and push initial parameters */
    LoadTester_SendStart();
    LoadTester_SendAllCurrentParams();
    LoadTester_SetLoad(0);

    while (1)
    {
        /* ================= UART1 polling: receive GUI commands ================= */
        if (HAL_UART_Receive(&huart1, &rx_byte, 1, 0) == HAL_OK)
        {
            if (g_cmd_type == CMD_NONE)
            {
                /* Framed command starters (payload ends with '#') */
                if      (rx_byte == '-') { g_cmd_type = CMD_LOAD_I; g_cmd_index = 0; memset(g_cmd_buffer,0,sizeof(g_cmd_buffer)); }
                else if (rx_byte == '+') { g_cmd_type = CMD_LVP;    g_cmd_index = 0; memset(g_cmd_buffer,0,sizeof(g_cmd_buffer)); }
                else if (rx_byte == '@') { g_cmd_type = CMD_OVP;    g_cmd_index = 0; memset(g_cmd_buffer,0,sizeof(g_cmd_buffer)); }
                else if (rx_byte == '$') { g_cmd_type = CMD_OCP;    g_cmd_index = 0; memset(g_cmd_buffer,0,sizeof(g_cmd_buffer)); }
                else if (rx_byte == '^') { g_cmd_type = CMD_OPP;    g_cmd_index = 0; memset(g_cmd_buffer,0,sizeof(g_cmd_buffer)); }
                else if (rx_byte == '&') { g_cmd_type = CMD_OAH;    g_cmd_index = 0; memset(g_cmd_buffer,0,sizeof(g_cmd_buffer)); }
                else if (rx_byte == '(') { g_cmd_type = CMD_OHP;    g_cmd_index = 0; memset(g_cmd_buffer,0,sizeof(g_cmd_buffer)); }
                else if (rx_byte == 'A') { g_cmd_type = CMD_CYCLES; g_cmd_index = 0; memset(g_cmd_buffer,0,sizeof(g_cmd_buffer)); }

                else
                {
                    /* Manual mode selectors from GUI checkboxes */
                    if (rx_byte == '3')
                    {
                        /* Manual charge is allowed only if battery is below Vmax(OVP) */
                        if (g_last_vbat < g_ovp_vmax)
                        {
                            g_mode  = MODE_SINGLE_CHARGE;
                            g_phase = PHASE_IDLE;

                            LoadTester_SetLoad(0);
                            SetChargeLED(1);
                            SetDischargeLED(0);
                        }
                        else
                        {
                            /* Already at/above Vmax -> do not enter charge mode */
                            g_mode  = MODE_IDLE;
                            g_phase = PHASE_IDLE;
                            ApplyIdleOutputs();
                            LoadTester_SetLoad(0);
                        }
                    }
                    else if (rx_byte == '4')
                    {
                        /* Manual discharge is allowed only if battery is above Vmin(LVP) */
                        if (g_last_vbat > g_lvp_vmin)
                        {
                            g_mode  = MODE_SINGLE_DISCHARGE;
                            g_phase = PHASE_IDLE;

                            LoadTester_SetLoad(1);
                            SetChargeLED(0);
                            SetDischargeLED(1);
                        }
                        else
                        {
                            /* Already at/below Vmin -> do not enter discharge mode */
                            g_mode  = MODE_IDLE;
                            g_phase = PHASE_IDLE;
                            ApplyIdleOutputs();
                            LoadTester_SetLoad(0);
                        }
                    }
                    /* Optional cancel */
                    else if (rx_byte == 'C' || rx_byte == 'D')
                    {
                        g_mode  = MODE_IDLE;
                        g_phase = PHASE_IDLE;
                        ApplyIdleOutputs();
                        LoadTester_SetLoad(0);
                    }
                }
            }
            else
            {
                /* Collect payload until '#' */
                if (rx_byte == '#')
                {
                    g_cmd_buffer[g_cmd_index] = '\0';
                    ProcessCommand(g_cmd_type, g_cmd_buffer);
                    g_cmd_type  = CMD_NONE;
                    g_cmd_index = 0;
                }
                else
                {
                    if (g_cmd_index < sizeof(g_cmd_buffer) - 1)
                        g_cmd_buffer[g_cmd_index++] = (char)rx_byte;
                }
            }
        }

        /* ================= Periodic tasks: every 100 ms ================= */
        if (HAL_GetTick() - last_tick > 100)
        {
            last_tick = HAL_GetTick();

            /* --- Read ADC channels --- */

            /* CH1: Battery voltage */
            HAL_ADC_Start(&hadc1);
            if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
                adc_raw_ch1 = HAL_ADC_GetValue(&hadc1);
								v1 = (((float)adc_raw_ch1 / 4095.0f) * 3.3f) * (1560000.0f / 560000.0f);
            }

            /* CH4: Current sensor voltage (raw) */
            HAL_ADC_Start(&hadc1);
            if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
                adc_raw_ch2 = HAL_ADC_GetValue(&hadc1);
                v2 = ((float)adc_raw_ch2 / 4095.0f) * 3.3f;
            }

            /* CH6: LM35 temperature sensor (10mV/°C) */
            HAL_ADC_Start(&hadc1);
            if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
                adc_raw_ch3 = HAL_ADC_GetValue(&hadc1);
                tempC = ((float)adc_raw_ch3 / 4095.0f) * 3.3f * 100.0f;
            }

            g_last_vbat = v1;

            /* --- Update state machine --- */
            UpdateStateMachine(g_last_vbat);

            /* --- Update LCD (keep within 16 chars per line) --- */
            char lcd_buf[17];

            LCD_Clear();

            /* Line 1: show OVP/LVP and cycle count */
            LCD_SetCursor(0, 0);
            snprintf(lcd_buf, sizeof(lcd_buf), "O%.1f L%.1f C%lu",
                     g_ovp_vmax, g_lvp_vmin, (unsigned long)g_cycle_count);
            LCD_Print(lcd_buf);

            /* Line 2: show mode and target */
            LCD_SetCursor(0, 1);
            const char *m = "IDLE";
            if      (g_mode == MODE_SINGLE_CHARGE)    m = "CHG";
            else if (g_mode == MODE_SINGLE_DISCHARGE) m = "DIS";
            else if (g_mode == MODE_AUTO_CYCLE)       m = "AUTO";

            snprintf(lcd_buf, sizeof(lcd_buf), "%s T%lu", m, (unsigned long)g_cycle_target);
            LCD_Print(lcd_buf);

            /* --- Send telemetry to GUI (same format) --- */
            char status_str[12];
            switch (g_mode)
            {
                case MODE_AUTO_CYCLE:       strcpy(status_str, "AUTO"); break;
                case MODE_SINGLE_CHARGE:    strcpy(status_str, "SCHG"); break;
                case MODE_SINGLE_DISCHARGE: strcpy(status_str, "SDIS"); break;
                default:                    strcpy(status_str, "IDLE"); break;
            }

            char tx_buf[96];
            int len = snprintf(tx_buf, sizeof(tx_buf),
                               "%.3f,%.3f,%.3f,%lu,%s\n",
                               v1, v2, tempC,
                               (unsigned long)g_cycle_count,
                               status_str);

            if (len > 0)
                HAL_UART_Transmit(&huart1, (uint8_t*)tx_buf, (uint16_t)len, 50);
        }
    }
}

/* ================== GPIO Helpers ================== */

static void SetChargeLED(uint8_t on)
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void SetDischargeLED(uint8_t on)
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void ApplyIdleOutputs(void)
{
    SetChargeLED(0);
    SetDischargeLED(0);
}

/* ================== Load Tester (UART2) Helpers ================== */

static void LoadTester_SendLine(const char *s)
{
    /* Most devices accept CRLF. If your tester needs only '\n', change here. */
    char buf[64];
    snprintf(buf, sizeof(buf), "%s\r\n", s);
    HAL_UART_Transmit(&huart2, (uint8_t*)buf, (uint16_t)strlen(buf), 200);
}

static void LoadTester_SendStart(void)
{
    LoadTester_SendLine("Start");
}

static void LoadTester_SetLoad(uint8_t on)
{
    if (on)
    {
        if (!g_load_on)
        {
            LoadTester_SendLine("ON");
            g_load_on = 1;
        }
    }
    else
    {
        if (g_load_on)
        {
            LoadTester_SendLine("OFF");
            g_load_on = 0;
        }
    }
}

static void LoadTester_SendAllCurrentParams(void)
{
    char out[48];

    /* Load current: x.xxA */
    snprintf(out, sizeof(out), "%.2fA", g_load_current_A);
    LoadTester_SendLine(out);

    /* LVP/OVP: one decimal */
    snprintf(out, sizeof(out), "LVP:%.1f", g_lvp_vmin);
    LoadTester_SendLine(out);

    snprintf(out, sizeof(out), "OVP:%.1f", g_ovp_vmax);
    LoadTester_SendLine(out);

    /* OCP: one decimal */
    snprintf(out, sizeof(out), "OCP:%.1f", g_ocp_A);
    LoadTester_SendLine(out);

    /* OPP: two decimals */
    snprintf(out, sizeof(out), "OPP:%.2f", g_opp_W);
    LoadTester_SendLine(out);

    /* OAH: three decimals */
    snprintf(out, sizeof(out), "OAH:%.3f", g_oah_Ah);
    LoadTester_SendLine(out);

    /* OHP: raw string */
    snprintf(out, sizeof(out), "OHP:%s", g_ohp_time);
    LoadTester_SendLine(out);
}

/* ================== GUI Command Processing ================== */

static void ProcessCommand(CmdType_t type, const char *payload)
{
    char out[48];

    switch (type)
    {
        case CMD_LOAD_I:
            g_load_current_A = (float)atof(payload);
            snprintf(out, sizeof(out), "%.2fA", g_load_current_A);
            LoadTester_SendLine(out);
            break;

        case CMD_LVP:
            g_lvp_vmin = (float)atof(payload);
            snprintf(out, sizeof(out), "LVP:%.1f", g_lvp_vmin);
            LoadTester_SendLine(out);
            break;

        case CMD_OVP:
            g_ovp_vmax = (float)atof(payload);
            snprintf(out, sizeof(out), "OVP:%.1f", g_ovp_vmax);
            LoadTester_SendLine(out);
            break;

        case CMD_OCP:
            g_ocp_A = (float)atof(payload);
            snprintf(out, sizeof(out), "OCP:%.1f", g_ocp_A);
            LoadTester_SendLine(out);
            break;

        case CMD_OPP:
            g_opp_W = (float)atof(payload);
            snprintf(out, sizeof(out), "OPP:%.2f", g_opp_W);
            LoadTester_SendLine(out);
            break;

        case CMD_OAH:
            g_oah_Ah = (float)atof(payload);
            snprintf(out, sizeof(out), "OAH:%.3f", g_oah_Ah);
            LoadTester_SendLine(out);
            break;

        case CMD_OHP:
            strncpy(g_ohp_time, payload, sizeof(g_ohp_time) - 1);
            g_ohp_time[sizeof(g_ohp_time) - 1] = '\0';
            snprintf(out, sizeof(out), "OHP:%s", g_ohp_time);
            LoadTester_SendLine(out);
            break;

        case CMD_CYCLES:
        {
            int n = atoi(payload);
            if (n > 0)
            {
                g_cycle_target = (uint32_t)n;
                g_cycle_count  = 0;

                g_mode  = MODE_AUTO_CYCLE;

                /* Choose initial phase with validity checks */
                if (g_last_vbat >= g_ovp_vmax)
                    g_phase = PHASE_DISCHARGING;  // charging is not allowed
                else if (g_last_vbat <= g_lvp_vmin)
                    g_phase = PHASE_CHARGING;     // discharging is not allowed
                else
                    g_phase = PHASE_CHARGING;
            }
            else
            {
                g_cycle_target = 0;
                g_cycle_count  = 0;
                g_mode  = MODE_IDLE;
                g_phase = PHASE_IDLE;
                ApplyIdleOutputs();
                LoadTester_SetLoad(0);
            }
            break;
        }

        default:
            break;
    }
}

/* ================== Main State Machine ================== */

static void UpdateStateMachine(float vbat)
{
    switch (g_mode)
    {
        case MODE_SINGLE_CHARGE:
            /* Charge only if below Vmax (OVP) */
            LoadTester_SetLoad(0);

            if (vbat >= g_ovp_vmax)
            {
                g_mode  = MODE_IDLE;
                g_phase = PHASE_IDLE;
                ApplyIdleOutputs();
            }
            else
            {
                SetChargeLED(1);
                SetDischargeLED(0);
            }
            break;

        case MODE_SINGLE_DISCHARGE:
            /* Discharge only if above Vmin (LVP) */
            if (vbat <= g_lvp_vmin)
            {
                g_mode  = MODE_IDLE;
                g_phase = PHASE_IDLE;
                ApplyIdleOutputs();
                LoadTester_SetLoad(0);
            }
            else
            {
                LoadTester_SetLoad(1);
                SetChargeLED(0);
                SetDischargeLED(1);
            }
            break;

        case MODE_AUTO_CYCLE:
        {
            switch (g_phase)
            {
                case PHASE_CHARGING:
                    /* Charge phase allowed only if below Vmax */
                    LoadTester_SetLoad(0);

                    if (vbat >= g_ovp_vmax)
                    {
                        SetChargeLED(0);
                        g_phase = PHASE_DISCHARGING;
                    }
                    else
                    {
                        SetChargeLED(1);
                        SetDischargeLED(0);
                    }
                    break;

                case PHASE_DISCHARGING:
                    /* Discharge phase allowed only if above Vmin */
                    if (vbat <= g_lvp_vmin)
                    {
                        /* One full discharge reached => count one cycle */
                        g_cycle_count++;

                        LoadTester_SetLoad(0);

                        if (g_cycle_count >= g_cycle_target)
                            g_phase = PHASE_FINAL_CHARGE;
                        else
                            g_phase = PHASE_CHARGING;
                    }
                    else
                    {
                        LoadTester_SetLoad(1);
                        SetChargeLED(0);
                        SetDischargeLED(1);
                    }
                    break;

                case PHASE_FINAL_CHARGE:
                    /* Final charge: load OFF until OVP, then stop */
                    LoadTester_SetLoad(0);

                    if (vbat >= g_ovp_vmax)
                    {
                        g_mode  = MODE_IDLE;
                        g_phase = PHASE_IDLE;
                        ApplyIdleOutputs();
                    }
                    else
                    {
                        SetChargeLED(1);
                        SetDischargeLED(0);
                    }
                    break;

                case PHASE_IDLE:
                default:
                    ApplyIdleOutputs();
                    LoadTester_SetLoad(0);
                    break;
            }
            break;
        }

        case MODE_IDLE:
        default:
            ApplyIdleOutputs();
            LoadTester_SetLoad(0);
            break;
    }
}

/* ================== Clock & Peripherals ================== */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 16;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
    RCC_OscInitStruct.PLL.PLLQ = 4;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|
                                  RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Analog inputs: PA1 (CH1), PA4 (CH4), PA6 (CH6) */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitStruct.Pin  = GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    hadc1.Instance                    = ADC1;
    hadc1.Init.ClockPrescaler         = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution             = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode           = ENABLE;
    hadc1.Init.ContinuousConvMode     = DISABLE;
    hadc1.Init.DiscontinuousConvMode  = ENABLE;
    hadc1.Init.NbrOfDiscConversion    = 1;
    hadc1.Init.ExternalTrigConvEdge   = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv       = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign              = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion        = 3;
    hadc1.Init.DMAContinuousRequests  = DISABLE;
    hadc1.Init.EOCSelection           = ADC_EOC_SINGLE_CONV;
    HAL_ADC_Init(&hadc1);

    /* Rank 1: CH1 (battery voltage) */
    sConfig.Channel      = ADC_CHANNEL_1;
    sConfig.Rank         = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);

    /* Rank 2: CH4 */
    sConfig.Channel = ADC_CHANNEL_4;
    sConfig.Rank    = 2;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);

    /* Rank 3: CH6 */
    sConfig.Channel = ADC_CHANNEL_6;
    sConfig.Rank    = 3;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);
}

static void MX_USART1_UART_Init(void)
{
    huart1.Instance        = USART1;
    huart1.Init.BaudRate   = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits   = UART_STOPBITS_1;
    huart1.Init.Parity     = UART_PARITY_NONE;
    huart1.Init.Mode       = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl  = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart1);
}

static void MX_USART2_UART_Init(void)
{
    /* Load Tester UART settings: 9600, 8N1, no flow control */
    huart2.Instance        = USART2;
    huart2.Init.BaudRate   = 9600;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits   = UART_STOPBITS_1;
    huart2.Init.Parity     = UART_PARITY_NONE;
    huart2.Init.Mode       = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl  = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart2);
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0|GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|
                           GPIO_PIN_10|GPIO_PIN_12|GPIO_PIN_13, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

    /* Two LEDs on PC0 and PC1 (charge/discharge indicators) */
    GPIO_InitStruct.Pin   = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* On-board LED */
    GPIO_InitStruct.Pin = LD2_Pin;
    HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

    /* LCD pins (same configuration as your original project) */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|
                          GPIO_PIN_10|GPIO_PIN_12|GPIO_PIN_13;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}

