/* Host stand-in for Core/Inc/usb.h (CubeMX): the PCD handle that the real
 * usbd_conf.c links the device library to. */
#ifndef USB_STACK_HOST_USB_H
#define USB_STACK_HOST_USB_H

#include "main.h"

extern PCD_HandleTypeDef hpcd_USB_FS;

#endif
