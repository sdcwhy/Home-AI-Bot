#ifndef MAXUSB_COMPAT_H_
#define MAXUSB_COMPAT_H_

/*
 * Compatibility shim for building the old USB CDC-ACM example (2017-era
 * MAXUSB API) against the MAXUSB library bundled with MSDK v2023_10.
 *
 * This header is force-included into every translation unit via
 * PROJ_CFLAGS += -include maxusb_compat.h (see Makefile).
 *
 * Mapping:
 *   - The old USB core API (usb_init, usb_connect, ...) was renamed with an
 *     MXC_USB_ prefix.
 *   - The USB protocol/descriptor typedefs were renamed with an MXC_USB_
 *     prefix.
 *   - The MAXUSB fifo driver uses the new MXC_SYS_Crit_Enter/Exit critical
 *     section API, which the MAX32625 legacy peripheral driver does not
 *     provide; on Cortex-M4 a critical section is just PRIMASK masking.
 */

/* Old core USB API -> new names */
#define usb_init            MXC_USB_Init
#define usb_connect         MXC_USB_Connect
#define usb_disconnect      MXC_USB_Disconnect
#define usb_sleep           MXC_USB_Sleep
#define usb_wakeup          MXC_USB_Wakeup
#define usb_event_enable    MXC_USB_EventEnable
#define usb_event_disable   MXC_USB_EventDisable
#define usb_event_clear     MXC_USB_EventClear
#define usb_event_handler   MXC_USB_EventHandler

/* Old USB protocol/descriptor type names -> new names */
#define usb_setup_pkt                   MXC_USB_SetupPkt
#define usb_device_descriptor_t         MXC_USB_device_descriptor_t
#define usb_configuration_descriptor_t  MXC_USB_configuration_descriptor_t
#define usb_interface_descriptor_t      MXC_USB_interface_descriptor_t
#define usb_endpoint_descriptor_t       MXC_USB_endpoint_descriptor_t

/* Critical section helpers missing from the legacy MAX32625 peripheral driver */
#define MXC_SYS_Crit_Enter() __disable_irq()
#define MXC_SYS_Crit_Exit()  __enable_irq()

#endif /* MAXUSB_COMPAT_H_ */
