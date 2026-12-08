/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <assert.h>
#include <stdio.h>

// Compile the real event handler with host stubs for the controller and IRQs.
#include "../usb/cdc_acm.c"

uint16_t usbd_get_ep_mps(uint8_t busid, uint8_t ep)
{
    (void)busid;
    (void)ep;
    return USB_BULK_EP_MPS_FS;
}

int usbd_ep_start_read(uint8_t busid, uint8_t ep, uint8_t *data, uint32_t length)
{
    (void)busid;
    (void)ep;
    (void)data;
    (void)length;
    return 0;
}

int main(void)
{
    assert(!usbIsConnected());
    assert(!usbIsConfigured());

    usbd_event_handler(0, USBD_EVENT_CONNECTED);
    assert(usbIsConnected());
    assert(!usbIsConfigured());
    usbd_event_handler(0, USBD_EVENT_CONFIGURED);
    assert(usbIsConfigured());

    // A suspended host must not keep the USB activity override asserted.
    usbd_event_handler(0, USBD_EVENT_SUSPEND);
    assert(usbIsConnected());
    assert(!usbIsConfigured());
    usbd_event_handler(0, USBD_EVENT_RESUME);
    assert(usbIsConfigured());

    usbd_event_handler(0, USBD_EVENT_SUSPEND);
    usbd_event_handler(0, USBD_EVENT_RESET);
    usbd_event_handler(0, USBD_EVENT_RESUME);
    assert(!usbIsConfigured());
    usbd_event_handler(0, USBD_EVENT_CONFIGURED);
    assert(usbIsConfigured());

    usbd_event_handler(0, USBD_EVENT_DISCONNECTED);
    assert(!usbIsConnected());
    assert(!usbIsConfigured());
    usbd_event_handler(0, USBD_EVENT_CONNECTED);
    assert(!usbIsConfigured());
    usbd_event_handler(0, USBD_EVENT_CONFIGURED);
    assert(usbIsConfigured());

    puts("HPMicro USB suspend/resume/reset/disconnect: PASS");
    return 0;
}
