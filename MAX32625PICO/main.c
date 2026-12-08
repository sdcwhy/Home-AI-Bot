/*******************************************************************************
*
* Permission is hereby granted, free of charge, to any person obtaining a
* copy of this software and associated documentation files (the "Software"),
* to deal in the Software without restriction, including without limitation
* the rights to use, copy, modify, merge, publish, distribute, sublicense,
* and/or sell copies of the Software, and to permit persons to whom the
* Software is furnished to do so, subject to the following conditions:
*
* The above copyright notice and this permission notice shall be included
* in all copies or substantial portions of the Software.
*
* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
* OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
* IN NO EVENT SHALL MAXIM INTEGRATED BE LIABLE FOR ANY CLAIM, DAMAGES
* OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
* ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
* OTHER DEALINGS IN THE SOFTWARE.
*
* Except as contained in this notice, the name of Maxim Integrated
* Products, Inc. shall not be used except as stated in the Maxim Integrated
* Products, Inc. Branding Policy.
*
* The mere transfer of this software does not imply any licenses
* of trade secrets, proprietary technology, copyrights, patents,
* trademarks, maskwork rights, or any other form of intellectual
* property whatsoever. Maxim Integrated Products, Inc. retains all
* ownership rights.
*
* $Date: 2016-04-08 16:56:13 -0500 (Fri, 08 Apr 2016) $
* $Revision: 22286 $
*
******************************************************************************/

/***** Includes *****/
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include "mxc_config.h"
#include "clkman.h"
#include "ioman.h"
#include "mxc_sys.h"
#include "nvic_table.h"
#include "tmr.h"
#include "uart.h"
#include "i2cm.h"
#include "board.h"
#include "gpio.h"
#include "spim.h"
#include "led.h"
#include "adc.h"

/***** Definitions *****/
#define FW_VERSION "v1.0.4"
#define MX25_BAUD 50000 // SPI Baud Rate (50kHz)

#define UART_TEST MXC_UART0
#define UART_TEST_IDX (MXC_UART_GET_IDX(UART_TEST))

#define ADT7420_ADDR      0x49
#define ADT7420_ADDR_ALT  0x48
#define SBS_BATT_ADDR     0x0B
#define REG_ADT_TEMP      0x00
#define REG_BATT_MODE     0x03
#define REG_BATT_TEMP     0x08
#define REG_BATT_VOLT     0x09
#define REG_BATT_CURR     0x0A
#define REG_BATT_SOC      0x0D
#define REG_BATT_FCC      0x10
#define REG_BATT_DESIGNCAP 0x18

#define I2C_SCAN_FIRST 0x08
#define I2C_SCAN_LAST  0x77
#define I2C_MAX_DEV    8

/***** Globals *****/
spim_req_t req;
gpio_cfg_t gpio;

static uint8_t i2c_dev[I2C_MAX_DEV];
static int i2c_dev_count;
static int i2c_ack_count;
static int i2c_ok;          /* 1 = 总线上扫到了真实器件 */
static int i2c_cfg_sel;     /* 0 = cfg A(板上3.3V)，1 = cfg B(DIP pin1) */
static uint8_t adt_addr = ADT7420_ADDR;
static int i2cm_init_err = E_UNINITIALIZED;

/***** Prototypes *****/
void initialise(void);
void spi_write(uint8_t *data);
void ContinuousTimer_handler(void);
void UART0_IRQHandler(void);
void delay_ms(uint32_t time); // delay in milliseconds
void set_bit(uint8_t port, uint8_t bit);
void clear_bit(uint8_t port, uint8_t bit);
uint8_t check_input(uint8_t port, uint8_t bit);

int i2c_scan(void);
int i2c_auto_probe(void);
void ioh_mux_cfg(int p36, int p22, int p23);
void i2c_bus_reinit(void);
uint32_t vddioh_mv(uint16_t *code_io, uint16_t *code_ioh);
int adt7420_read(float *tempC);
int sbs_read_word(uint8_t reg, uint16_t *val);

/***** Functions *****/
/* 逐地址探测（只发地址+STOP）：ACK 则说明该地址有器件 */
int i2c_scan(void)
{
    int addr;

    i2c_dev_count = 0;
    i2c_ack_count = 0;
    for (addr = I2C_SCAN_FIRST; addr <= I2C_SCAN_LAST; addr++)
    {
        if (I2CM_Write(MXC_I2CM0, (uint8_t)addr, NULL, 0, NULL, 0) == E_NO_ERROR)
        {
            i2c_ack_count++;
            if (i2c_dev_count < I2C_MAX_DEV)
                i2c_dev[i2c_dev_count++] = (uint8_t)addr;
        }
    }
    return i2c_dev_count;
}

int adt7420_read(float *tempC)
{
    uint8_t tx = REG_ADT_TEMP;
    uint8_t rx[2];
    int ret = I2CM_Read(MXC_I2CM0, adt_addr, &tx, 1, rx, 2);
    if (ret != 2)
        return ret;

    int16_t raw = (int16_t)((rx[0] << 8) | rx[1]);
    *tempC = raw / 128.0f;
    return E_NO_ERROR;
}

int sbs_read_word(uint8_t reg, uint16_t *val)
{
    uint8_t rx[2];
    int ret = I2CM_Read(MXC_I2CM0, SBS_BATT_ADDR, &reg, 1, rx, 2);
    if (ret != 2)
        return ret;
    *val = ((uint16_t)rx[1] << 8) | rx[0];
    return E_NO_ERROR;
}

/* VDDIOH 模拟开关配置（MAX32625PICO 手册 Table: VDDIOH/1-Wire Configuration）
 *   p36 = P3_6 (3V3_IOH_EN)，p22 = P2_2 (IOH_1W_EN)，p23 = P2_3 (SWD_DIP_SEL)
 *   (1,0,0) -> VDDIOH = 板上 3.3V
 *   (0,1,0) -> VDDIOH = DIP pin 1 外部输入
 */
void ioh_mux_cfg(int p36, int p22, int p23)
{
    gpio_cfg_t g;

    g.func = GPIO_FUNC_GPIO;

    g.port = 3; g.mask = 0x40; g.pad = GPIO_PAD_NORMAL;
    GPIO_Config(&g);
    if (p36) GPIO_OutSet(&g); else GPIO_OutClr(&g);

    g.port = 2; g.mask = 0x04; g.pad = GPIO_PAD_NORMAL;
    GPIO_Config(&g);
    if (p22) GPIO_OutSet(&g); else GPIO_OutClr(&g);

    g.mask = 0x08;
    GPIO_Config(&g);
    if (p23) GPIO_OutSet(&g); else GPIO_OutClr(&g);
}

void i2c_bus_reinit(void)
{
    ioman_cfg_t io_cfg = IOMAN_I2CM(0, 1, 0);
    sys_cfg_i2cm_t cfg;

    cfg.clk_scale = CLKMAN_SCALE_DIV_1;
    cfg.io_cfg = io_cfg;
    i2cm_init_err = I2CM_Init(MXC_I2CM0, &cfg, I2CM_SPEED_100KHZ);
}

/* ADC 测 VDDIO/VDDIOH，以 VDDIO=1800mV 为基准换算 VDDIOH，返回 mV */
uint32_t vddioh_mv(uint16_t *code_io, uint16_t *code_ioh)
{
    ADC_StartConvert(ADC_CH_VDDIO_DIV_4, 0, 0);
    ADC_GetData(code_io);
    ADC_StartConvert(ADC_CH_VDDIOH_DIV_4, 0, 0);
    ADC_GetData(code_ioh);

    if (*code_io == 0)
        return 0;
    return (uint32_t)(1800.0f * (*code_ioh) / (*code_io));
}

/* 依次尝试两种 VDDIOH 方案并全地址扫描，选真正有器件的那个。
 * 返回 1 表示扫到了真实器件（假 ACK 不算）。 */
int i2c_auto_probe(void)
{
    static int adc_ready = 0;
    int i, cfg, chosen = -1;
    uint16_t c_io = 0, c_ioh = 0;

    if (!adc_ready)
    {
        if (ADC_Init() != E_NO_ERROR)
            printf("ADC init failed\r\n");
        adc_ready = 1;
    }

    for (cfg = 0; cfg < 2; cfg++)
    {
        uint32_t mv;

        /* A: VDDIOH=板上 3.3V    B: VDDIOH=DIP pin1 外部 3.3V */
        if (cfg == 0)
            ioh_mux_cfg(1, 0, 0);
        else
            ioh_mux_cfg(0, 1, 0);
        delay_ms(30);
        i2c_bus_reinit();

        mv = vddioh_mv(&c_io, &c_ioh);
        i2c_scan();

        printf("I2C cfg%c: VDDIOH=%u mV io=%u ioh=%u init=%d SCL=%d SDA=%d ack=%d:",
               (cfg == 0) ? 'A' : 'B', (unsigned int)mv, c_io, c_ioh, i2cm_init_err,
               (MXC_I2CM0->bb & MXC_F_I2CM_BB_BB_SCL_IN_VAL) ? 1 : 0,
               (MXC_I2CM0->bb & MXC_F_I2CM_BB_BB_SDA_IN_VAL) ? 1 : 0, i2c_ack_count);
        if (i2c_dev_count == 0)
            printf(" none");
        for (i = 0; i < i2c_dev_count; i++)
            printf(" 0x%02X", i2c_dev[i]);
        printf("\r\n");

        /* 真正的器件只会占少数地址；ACK 数过多说明总线悬空/未供电（假 ACK） */
        if (chosen < 0 && i2c_ack_count > 0 &&
            i2c_ack_count < (I2C_SCAN_LAST - I2C_SCAN_FIRST) / 2)
            chosen = cfg;
    }

    i2c_ok = (chosen >= 0);
    if (chosen < 0)
        chosen = 0;                 /* 都失败时保留 A，便于对照日志 */
    i2c_cfg_sel = chosen;

    if (chosen == 0)
        ioh_mux_cfg(1, 0, 0);
    else
        ioh_mux_cfg(0, 1, 0);
    delay_ms(30);
    i2c_bus_reinit();
    i2c_scan();

    adt_addr = 0;
    for (i = 0; i < i2c_dev_count; i++)
    {
        if (i2c_dev[i] == ADT7420_ADDR || i2c_dev[i] == ADT7420_ADDR_ALT)
        {
            adt_addr = i2c_dev[i];
            break;
        }
    }
    if (adt_addr == 0)
        adt_addr = ADT7420_ADDR;    /* 没扫到也保留默认地址，便于对照报错 */

    printf("I2C active cfg%c, core=%u Hz, ADT7420 addr=0x%02X\r\n",
           (chosen == 0) ? 'A' : 'B', (unsigned int)SystemCoreClock, adt_addr);

    return i2c_ok;
}

//***************************** Set up Micro ***********************************
void initialise(void)
{
uint16_t error;
sys_cfg_spim_t sys_cfg_spi;

//***************************** Set up Interrupts ******************************
NVIC_SetVector(TMR1_0_IRQn, ContinuousTimer_handler);
TMR32_EnableINT(MXC_TMR1);

NVIC_ClearPendingIRQ(MXC_UART_GET_IRQ(0));
NVIC_DisableIRQ(MXC_UART_GET_IRQ(0));
NVIC_SetPriority(MXC_UART_GET_IRQ(0), 1);
NVIC_EnableIRQ(MXC_UART_GET_IRQ(0));

//***************************** Set up Timer 1 *********************************
tmr_prescale_t prescale = TMR_PRESCALE_DIV_2_12;
error = TMR_Init(MXC_TMR1, prescale, NULL);

if(error != E_NO_ERROR)
{
printf("Error in timer setup %d\n", error);
delay_ms(10);
}

//***************************** GPIO Ports *************************************
gpio.port = 0;
gpio.mask = 0xFF;
gpio.func = GPIO_FUNC_GPIO;
gpio.pad = GPIO_PAD_NORMAL;
GPIO_Config(&gpio);

// 3.3V I/O 由 IOH 模拟开关提供，具体方案在 main() 启动时自动探测
ioh_mux_cfg(1, 0, 0);
delay_ms(20);   // 等 3.3V 输出稳定

// P1.6/P1.7 先置高阻，随后由 IOMAN 路由到 I2CM0
gpio.port = 1;
gpio.mask = 0xC0;
gpio.func = GPIO_FUNC_GPIO;
gpio.pad = GPIO_PAD_INPUT;
GPIO_Config(&gpio);

// 关键：I2C 引脚改用 VDDIOH(3.3V) 电平。默认 VDDIO 只有 1.8V，
// 3.3V 的 ADT7420/SBS 电池会把 1.8V 高电平判为低，永远 NACK。
SYS_IOMAN_UseVDDIOH(&gpio);

gpio.port = 2;
gpio.mask = 0x70;
gpio.func = GPIO_FUNC_GPIO;
gpio.pad = GPIO_PAD_OPEN_DRAIN;
GPIO_Config(&gpio);

gpio.port = 2;
gpio.mask = 0x80;
gpio.func = GPIO_FUNC_GPIO;
gpio.pad = GPIO_PAD_INPUT_PULLUP;
GPIO_Config(&gpio);

gpio.port = 4;
gpio.mask = 0xF0;
gpio.func = GPIO_FUNC_GPIO;
gpio.pad = GPIO_PAD_NORMAL;
GPIO_Config(&gpio);

// I2CM0 路由 + 初始化
ioman_cfg_t io_cfg = IOMAN_I2CM(0, 1, 0);
sys_cfg_i2cm_t i2cm_sys_cfg;
i2cm_sys_cfg.clk_scale = CLKMAN_SCALE_DIV_1;
i2cm_sys_cfg.io_cfg = io_cfg;
i2cm_init_err = I2CM_Init(MXC_I2CM0, &i2cm_sys_cfg, I2CM_SPEED_100KHZ);

//***************************** Initialise SPIM ********************************
spim_cfg_t cfg_spi;
cfg_spi.mode = 3;
cfg_spi.ssel_pol = 0;
cfg_spi.baud = MX25_BAUD;

sys_cfg_spi.io_cfg = (ioman_cfg_t)IOMAN_SPIM0( 1, 1, 0, 0, 0, 0, 0, 1);
sys_cfg_spi.clk_scale = CLKMAN_SCALE_DIV_256;
SPIM_Init(MXC_SPIM0, &cfg_spi, &sys_cfg_spi);

//***************************** Initialise UART ********************************
uart_cfg_t test_uart_cfg;
test_uart_cfg.parity = UART_PARITY_DISABLE;
test_uart_cfg.size = UART_DATA_SIZE_8_BITS;
test_uart_cfg.cts = 0;
test_uart_cfg.rts = 0;
test_uart_cfg.baud = 1800000;
test_uart_cfg.extra_stop = 0;

sys_cfg_uart_t sys_cfg_uart;
sys_cfg_uart.clk_scale = CLKMAN_SCALE_AUTO;
sys_cfg_uart.io_cfg = (ioman_cfg_t)IOMAN_UART(0, IOMAN_MAP_A, IOMAN_MAP_A, IOMAN_MAP_A, 1, 1, 1);

UART_Init(MXC_UART0, &test_uart_cfg, &sys_cfg_uart);

MXC_UART0->inten |= (MXC_F_UART_INTEN_RX_FIFO_NOT_EMPTY);
}

/******************************************************************************/
void read_cb(uart_req_t* req, int error)
{

}

// ****************** SPI Transaction ******************************************
void spi_write(uint8_t *data)
{
req.len = 2;
req.tx_data = data;
req.rx_data = NULL;
req.deass = 1;
SPIM_Trans(MXC_SPIM0, &req);
}

//***************************** Timer Interrupt Handler ************************
void ContinuousTimer_handler(void)
{
TMR32_ClearFlag(MXC_TMR1);
}

// ****************** UART0 Interrupt Handler **********************************
void UART0_IRQHandler(void)
{
uint8_t data;
mxc_uart_fifo_regs_t *fifo;

fifo = MXC_UART_GET_FIFO(0);

MXC_UART0->intfl |= MXC_F_UART_INTFL_TX_DONE;
MXC_UART0->intfl |= MXC_F_UART_INTFL_RX_FIFO_NOT_EMPTY;

data = fifo->rx;
(void)data;
LED_On(1);
set_bit(4, 4);
delay_ms(100);
LED_Off(1);
clear_bit(4, 4);
}

//***************************** Delay ******************************************
void delay_ms(uint32_t time)
{
tmr32_cfg_t cont_cfg;
uint16_t error;

cont_cfg.mode = TMR32_MODE_CONTINUOUS;
cont_cfg.polarity = TMR_POLARITY_INIT_LOW;

error = TMR32_TimeToTicks(MXC_TMR1, time, TMR_UNIT_MILLISEC, &(cont_cfg.compareCount));

if(error != E_NO_ERROR)
{
printf("Error in timer setup %d\n", error);
delay_ms(10);
}

TMR32_Config(MXC_TMR1, &cont_cfg);
TMR32_Start(MXC_TMR1);

while(MXC_TMR1->intfl == 0)
{

}
}

// ****************** Set Port Pin *********************************************
void set_bit(uint8_t port, uint8_t bit)
{
gpio_cfg_t port_num;
port_num.port = port;
port_num.mask = (1U << bit);
GPIO_OutSet(&port_num);
}

// ****************** Clear Port Pin *******************************************
void clear_bit(uint8_t port, uint8_t bit)
{
gpio_cfg_t port_num;
port_num.port = port;
port_num.mask = (1U << bit);
GPIO_OutClr(&port_num);
}

// ****************** Check Input Port Pin *************************************
uint8_t check_input(uint8_t port, uint8_t bit)
{
gpio_cfg_t port_num;
port_num.port = port;
port_num.mask = (1U << bit);
return GPIO_InGet(&port_num);
}

// ****************** MAIN *****************************************************
int main(void)
{
uint8_t txdata[1];
uint8_t rxdata[1];
uint8_t spi_data[2] = {0x55, 0x55};
txdata[0] = 0xAA;

/* Send printf output immediately over USB CDC instead of buffering it. */
setvbuf(stdout, NULL, _IONBF, 0);

/* Initialize the board BSP: PICO bootloader cleanup, LEDs, pushbutton and
 * the USB CDC-ACM console used by printf(). */
if (Board_Init() != E_NO_ERROR)
{
    while (1);
}

initialise();

printf("\r\nMAX32625PICO firmware %s\r\n", FW_VERSION);

memset(rxdata, 0x0, 1);

uart_req_t read_req;
read_req.data = rxdata;
read_req.len = 128;
read_req.callback = read_cb;

UART_ReadAsync(MXC_UART1, &read_req);

printf("\033[2J");
printf("\033[H");
delay_ms(1000);   // 等传感器上电稳定

/* I2C 上电自检：两种 VDDIOH 供电方案各测一次，选总线真正有器件的那个 */
i2c_auto_probe();

while(1)
{
    LED_On(0);
    delay_ms(500);
    LED_Off(0);

    LED_On(1);
    delay_ms(500);
    LED_Off(1);

    LED_On(2);
    delay_ms(500);
    LED_Off(2);

    spi_write(spi_data);
    UART_Write(MXC_UART0, txdata, 1);
    delay_ms(10);
    printf("Hello from the PICO %s\n", FW_VERSION);

    /* 没扫到器件时持续重试，插拔/上电顺序变化后无需复位 */
    if (!i2c_ok)
        i2c_auto_probe();

    float adtTemp = -999.0f;
    if (adt7420_read(&adtTemp) == E_NO_ERROR)
    {
        printf("ADT7420(0x%02X): %.2f C | ", adt_addr, adtTemp);
    }
    else
    {
        printf("ADT7420(0x%02X): ERR | ", adt_addr);
    }

    uint16_t mode, tempRaw, voltRaw, currRaw, soc, fcc, designCap;
    int sbs_ok = 0;
    if (sbs_read_word(REG_BATT_MODE, &mode) == E_NO_ERROR &&
        sbs_read_word(REG_BATT_TEMP, &tempRaw) == E_NO_ERROR &&
        sbs_read_word(REG_BATT_VOLT, &voltRaw) == E_NO_ERROR &&
        sbs_read_word(REG_BATT_CURR, &currRaw) == E_NO_ERROR &&
        sbs_read_word(REG_BATT_SOC, &soc) == E_NO_ERROR &&
        sbs_read_word(REG_BATT_FCC, &fcc) == E_NO_ERROR &&
        sbs_read_word(REG_BATT_DESIGNCAP, &designCap) == E_NO_ERROR)
    {
        sbs_ok = 1;
    }

    if (sbs_ok)
    {
        float battTempC = tempRaw / 10.0f - 273.15f;
        int16_t curr = (int16_t)currRaw;
        /* BatteryMode bit0: 0 = mA/mAh，1 = mW/mWh */
        const char *unit = (mode & 0x0001) ? "mWh" : "mAh";
        printf("SBS(0x0B): mode=0x%04X T=%.1fC V=%umV I=%dmA SOC=%u%% FCC=%u Design=%u %s\r\n",
               mode, battTempC, voltRaw, curr, soc, fcc, designCap, unit);
    }
    else
    {
        printf("SBS battery read error\r\n");
    }
    delay_ms(10);
}
}
