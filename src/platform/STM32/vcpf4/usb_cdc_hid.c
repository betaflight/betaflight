/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>

#include "platform.h"

#ifdef USE_USB_CDC_HID

#include "vcpf4/usbd_cdc_vcp.h"
#include "io/usb_cdc_hid.h"

#include "common/utils.h"

#include "usbd_hid_core.h"
#include "usbd_hid_cdc_wrapper.h"

// A report larger than the endpoint would be truncated by USBD_HID_SendReport()
STATIC_ASSERT(HID_IN_PACKET >= USB_CDC_HID_REPORT_SIZE, hid_report_fits_endpoint);

void sendReport(uint8_t *report, uint8_t len)
{
    // The HID endpoint is open only when the CDC+HID composite class is active
    if (USB_OTG_dev.dev.class_cb != &USBD_HID_CDC_cb) {
        return;
    }

    USBD_HID_SendReport(&USB_OTG_dev, report, len);
}

#endif
