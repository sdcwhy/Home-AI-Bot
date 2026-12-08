/*******************************************************************************
 * Copyright (C) 2016 Maxim Integrated Products, Inc., All Rights Reserved.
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
 * $Date: 2017-09-21 15:43:51 -0500 (Thu, 21 Sep 2017) $
 * $Revision: 30962 $
 *
 ******************************************************************************/

#include "../../EvKit_V1/Include/board.h"

#include <stdio.h>
#include "mxc_config.h"
#include "mxc_assert.h"
#include "gpio.h"
#include "uart.h"
#include "spim.h"
#include "max14690.h"

#include <stddef.h>
#include "mxc_sys.h"
#include "pwrman_regs.h"
#include "lp.h"
#include "usb_event.h"
#include "enumerate.h"
#include "cdc_acm.h"
#include "descriptors.h"

/***** Definitions *****/

#define EVENT_ENUM_COMP     MAXUSB_NUM_EVENTS
#define EVENT_REMOTE_WAKE   (EVENT_ENUM_COMP + 1)

#define WORKAROUND_TIMER    0           // Timer used for USB wakeup workaround
#define TMRn_IRQHandler     TMR0_IRQHandler
#define MXC_TMRn            MXC_TMR_GET_TMR(WORKAROUND_TIMER)
#define TMRn_IRQn           MXC_TMR_GET_IRQ_32(WORKAROUND_TIMER)

/***** Global Data *****/
volatile int configured;
volatile int suspended;
volatile unsigned int event_flags;
int remote_wake_en;

/***** Function Prototypes *****/
static int setconfig_callback(usb_setup_pkt *sud, void *cbdata);
static int setfeature_callback(usb_setup_pkt *sud, void *cbdata);
static int clrfeature_callback(usb_setup_pkt *sud, void *cbdata);
static int event_callback(maxusb_event_t evt, void *data);
static void usb_app_sleep(void);
static void usb_app_wakeup(void);
static int usb_read_callback(void);

/* This EP assignment must match the Configuration Descriptor */
static const acm_cfg_t acm_cfg = {
  1,                  /* EP OUT */
  MXC_USB_MAX_PACKET, /* OUT max packet size */
  2,                  /* EP IN */
  MXC_USB_MAX_PACKET, /* IN max packet size */
  3,                  /* EP Notify */
  MXC_USB_MAX_PACKET, /* Notify max packet size */
};




static volatile int usb_read_complete;

/***** Global Variables *****/

// LEDs
// Note: EvKit board uses 3.3v supply so these must be open-drain.
const gpio_cfg_t led_pin[] = {
    { PORT_2, PIN_4, GPIO_FUNC_GPIO, GPIO_PAD_OPEN_DRAIN },
    { PORT_2, PIN_5, GPIO_FUNC_GPIO, GPIO_PAD_OPEN_DRAIN },
    { PORT_2, PIN_6, GPIO_FUNC_GPIO, GPIO_PAD_OPEN_DRAIN }
};
const unsigned int num_leds = (sizeof(led_pin) / sizeof(gpio_cfg_t));

// Pushbuttons
const gpio_cfg_t pb_pin[] = {
    { PORT_2, PIN_7, GPIO_FUNC_GPIO, GPIO_PAD_INPUT_PULLUP }
};
const unsigned int num_pbs = (sizeof(pb_pin) / sizeof(gpio_cfg_t));

// EM9301 BTLE Radio
const gpio_cfg_t hci_rst = { PORT_3, PIN_5, GPIO_FUNC_GPIO, GPIO_PAD_NORMAL };
const gpio_cfg_t hci_irq = { PORT_4, PIN_1, GPIO_FUNC_GPIO, GPIO_PAD_INPUT_PULLUP };
const gpio_cfg_t hci_spi = { PORT_2, (PIN_4 | PIN_5 | PIN_6 | PIN_7), GPIO_FUNC_GPIO, GPIO_PAD_NORMAL };

// MAX14690 PMIC
const max14690_cfg_t max14690_cfg = {
  .ldo2mv = 3300, /* 3.3v in mV, connected to VDDB */
  .ldo2mode = MAX14690_LDO_MPC1, /* Enalbe LDO2 when +5v is present on VBUS */
  .ldo3mv = 3300,  /* 3.3v is L3OUT -- optional */
  .ldo3mode = MAX14690_LDO_ENABLED
};
const sys_cfg_i2cm_t max14690_sys_cfg = {
        .clk_scale = CLKMAN_SCALE_DIV_1,
        .io_cfg = IOMAN_I2CM(MAX14690_I2CM_INST, 1, 0)
};
const gpio_cfg_t max14690_int   = { PORT_4, PIN_5, GPIO_FUNC_GPIO, GPIO_PAD_INPUT_PULLUP };
const gpio_cfg_t max14690_mpc0  = { PORT_3, PIN_4, GPIO_FUNC_GPIO, GPIO_PAD_NORMAL };
const gpio_cfg_t max14690_pfn2  = { PORT_4, PIN_7, GPIO_FUNC_GPIO, GPIO_PAD_NORMAL };

// NHD12832 OLED Display
const sys_cfg_spim_t nhd12832_sys_cfg = {
        .clk_scale = CLKMAN_SCALE_AUTO,
        .io_cfg = IOMAN_SPIM0(1, 1, 0, 0, 0, 0, 0, 0)
};
const gpio_cfg_t nhd12832_spi = { PORT_0, (PIN_4 | PIN_5 | PIN_7), GPIO_FUNC_GPIO, GPIO_PAD_NORMAL };
const gpio_cfg_t nhd12832_res = { PORT_3, PIN_6, GPIO_FUNC_GPIO, GPIO_PAD_NORMAL };
const gpio_cfg_t nhd12832_dc  = { PORT_3, PIN_7, GPIO_FUNC_GPIO, GPIO_PAD_NORMAL };
const spim_cfg_t nhd12832_spim_cfg = {0, SPIM_SSEL0_LOW, 1000000};

/***** File Scope Variables *****/

/******************************************************************************/
void mxc_assert(const char *expr, const char *file, int line)
{
    printf("MXC_ASSERT %s #%d: (%s)\n", file, line, expr);
    while (1);
}

/******************************************************************************/
// This function will get called early in system initialization
void low_level_init(void)
{
    /* The MAX32625PICO board utilizes a bootloader that can leave some
     * peripherals in a partially configured state.  This function resets
     * those to allow proper initialization.
     */
    MXC_IOMAN->uart0_req = 0x0;         // Clear any requests
    MXC_IOMAN->uart1_req = 0x0;         // Clear any requests

    MXC_GPIO->inten[2] = 0x0;           // Clear interrupt enable
    MXC_GPIO->int_mode[2] = 0x0;        // Clear interrupt mode
    MXC_GPIO->in_mode[2] = 0x22222222;  // Clear input mode
    MXC_GPIO->out_val[2] = 0x0;         // Clear output value
    MXC_GPIO->out_mode[2] = 0xFFFFFFFF; // Clear output mode
}


int Board_Init(void)
{
    int err;

    low_level_init();

    if ((err = LED_Init()) != E_NO_ERROR) {
		MXC_ASSERT_FAIL();
		return err;
	}

    if ((err = Console_Init()) != E_NO_ERROR) {
        MXC_ASSERT_FAIL();
        return err;
    }

    if ((err = PB_Init()) != E_NO_ERROR) {
        MXC_ASSERT_FAIL();
        return err;
    }


    return E_NO_ERROR;
}


/******************************************************************************/
int Console_Init(void)
{
    printf("\n\n***** MAX32625 USB CDC-ACM Example *****\n");
    printf("Waiting for VBUS...\n");

    /* Initialize state */
    configured = 0;
    suspended = 0;
    event_flags = 0;
    remote_wake_en = 0;

    /* Enable the USB clock and power */
    SYS_USB_Enable(1);

    /* Initialize the usb module */
    if (usb_init(NULL) != 0) {
        printf("usb_init() failed\n");
        while (1);
    }

    /* Initialize the enumeration module */
    if (enum_init() != 0) {
        printf("enum_init() failed\n");
        while (1);
    }

    /* Register enumeration data */
    enum_register_descriptor(ENUM_DESC_DEVICE, (uint8_t*)&device_descriptor, 0);
    enum_register_descriptor(ENUM_DESC_CONFIG, (uint8_t*)&config_descriptor, 0);
    enum_register_descriptor(ENUM_DESC_STRING, lang_id_desc, 0);
    enum_register_descriptor(ENUM_DESC_STRING, mfg_id_desc, 1);
    enum_register_descriptor(ENUM_DESC_STRING, prod_id_desc, 2);

    /* Handle configuration */
    enum_register_callback(ENUM_SETCONFIG, setconfig_callback, NULL);

    /* Handle feature set/clear */
    enum_register_callback(ENUM_SETFEATURE, setfeature_callback, NULL);
    enum_register_callback(ENUM_CLRFEATURE, clrfeature_callback, NULL);

    /* Initialize the class driver */
    if (acm_init(&config_descriptor.comm_interface_descriptor) != 0) {
        printf("acm_init() failed\n");
        while (1);
    }

    /* Register callbacks */
    usb_event_enable(MAXUSB_EVENT_NOVBUS, event_callback, NULL);
    usb_event_enable(MAXUSB_EVENT_VBUS, event_callback, NULL);
    acm_register_callback(ACM_CB_READ_READY, usb_read_callback);
    usb_read_complete = 0;

    /* Force a USB disconnect/connect cycle. When the MCU is reset while VBUS
     * is already present (started by the PICO bootloader or a debugger reset),
     * no VBUS transition event is generated. Without a visible disconnect the
     * host keeps the previous enumeration and never sends SET_CONFIGURATION,
     * so the CDC port never becomes usable. */
    usb_disconnect();
    for (volatile uint32_t i = 0; i < 2000000; i++) {
        __NOP();
    }
    usb_connect();

    /* Start with USB in low power mode */
    usb_app_sleep();
    NVIC_EnableIRQ(USB_IRQn);

    return E_NO_ERROR;
}

/******************************************************************************/
int Console_PrepForSleep(void)
{
#if defined ( __GNUC__ )
    fflush(stdout);
#endif /* __GNUC__ */
    return UART_PrepForSleep(MXC_UART_GET_UART(CONSOLE_UART));
}

/******************************************************************************/
void Board_nhd12832_Init(void)
{
    /* This display is a 3.3v interface use VDDIOH*/
    SYS_IOMAN_UseVDDIOH(&nhd12832_spi);
    SYS_IOMAN_UseVDDIOH(&nhd12832_res);
    SYS_IOMAN_UseVDDIOH(&nhd12832_dc);
}


/******************************************************************************/


/******************************************************************************/
static int setconfig_callback(usb_setup_pkt *sud, void *cbdata)
{
    /* Confirm the configuration value */
    if (sud->wValue == config_descriptor.config_descriptor.bConfigurationValue) {
        configured = 1;
        MXC_SETBIT(&event_flags, EVENT_ENUM_COMP);
        return acm_configure(&acm_cfg); /* Configure the device class */
    } else if (sud->wValue == 0) {
        configured = 0;
        return acm_deconfigure();
    }

    return -1;
}

/******************************************************************************/
static int setfeature_callback(usb_setup_pkt *sud, void *cbdata)
{
    if(sud->wValue == FEAT_REMOTE_WAKE) {
        remote_wake_en = 1;
    } else {
        // Unknown callback
        return -1;
    }

    return 0;
}

/******************************************************************************/
static int clrfeature_callback(usb_setup_pkt *sud, void *cbdata)
{
    if(sud->wValue == FEAT_REMOTE_WAKE) {
        remote_wake_en = 0;
    } else {
        // Unknown callback
        return -1;
    }

    return 0;
}

/******************************************************************************/
static void usb_app_sleep(void)
{
    usb_sleep();
    MXC_PWRMAN->pwr_rst_ctrl &= ~MXC_F_PWRMAN_PWR_RST_CTRL_USB_POWERED;
    if (MXC_USB->dev_cn & MXC_F_USB_DEV_CN_CONNECT) {
        usb_event_clear(MAXUSB_EVENT_DPACT);
        usb_event_enable(MAXUSB_EVENT_DPACT, event_callback, NULL);
    } else {
        usb_event_disable(MAXUSB_EVENT_DPACT);
    }
    suspended = 1;
}

/******************************************************************************/
static void usb_app_wakeup(void)
{
    usb_event_disable(MAXUSB_EVENT_DPACT);
    MXC_PWRMAN->pwr_rst_ctrl |= MXC_F_PWRMAN_PWR_RST_CTRL_USB_POWERED;
    usb_wakeup();
    suspended = 0;
}

/******************************************************************************/
static int event_callback(maxusb_event_t evt, void *data)
{
    /* Set event flag */
    MXC_SETBIT(&event_flags, evt);

    switch (evt) {
        case MAXUSB_EVENT_NOVBUS:
            usb_event_disable(MAXUSB_EVENT_BRST);
            usb_event_disable(MAXUSB_EVENT_SUSP);
            usb_event_disable(MAXUSB_EVENT_DPACT);
            usb_disconnect();
            configured = 0;
            enum_clearconfig();
            acm_deconfigure();
            usb_app_sleep();
            break;
        case MAXUSB_EVENT_VBUS:
            usb_event_clear(MAXUSB_EVENT_BRST);
            usb_event_enable(MAXUSB_EVENT_BRST, event_callback, NULL);
            usb_event_clear(MAXUSB_EVENT_SUSP);
            usb_event_enable(MAXUSB_EVENT_SUSP, event_callback, NULL);
            usb_connect();
            usb_app_sleep();
            break;
        case MAXUSB_EVENT_BRST:
            usb_app_wakeup();
            enum_clearconfig();
            acm_deconfigure();
            configured = 0;
            suspended = 0;
            break;
        case MAXUSB_EVENT_SUSP:
            usb_app_sleep();
            break;
        case MAXUSB_EVENT_DPACT:
            usb_app_wakeup();
            break;
        default:
            break;
    }

    return 0;
}

/******************************************************************************/
static int usb_read_callback(void)
{
    usb_read_complete = 1;
    return 0;
}

/******************************************************************************/
void USB_IRQHandler(void)
{
    usb_event_handler();
}

