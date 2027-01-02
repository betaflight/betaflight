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

#pragma once

#include <pthread.h>
#include "dyad.h"
#include "io/serial.h"

#define RX_BUFFER_SIZE    1400
// tcpDyadUpdate empties it every millisecond or so
#define TX_BUFFER_SIZE    8192

typedef struct {
    serialPort_t port;
    uint8_t rxBuffer[RX_BUFFER_SIZE];
    uint8_t txBuffer[TX_BUFFER_SIZE];

    dyad_Stream *serv;
    dyad_Stream *conn;
    pthread_mutex_t txLock;
    pthread_mutex_t rxLock;
    bool connected;
    uint16_t clientCount;
    uint8_t id;
} tcpPort_t;


// tcpPort API
void tcpDataIn(tcpPort_t *instance, uint8_t* ch, int size);

bool tcpIsStart(void);
// dyad is not thread-safe: the TCP thread runs dyad_update while the main
// thread opens the UART listeners. Both hold one lock while they touch
// dyad's stream list: the main thread through tcpDyadLock/tcpDyadUnlock,
// the TCP thread through tcpDyadUpdate, which lets a waiting main thread in.
// serialWrite only fills the TX buffer; tcpDyadUpdate hands it to dyad.
void tcpDyadLock(void);
void tcpDyadUnlock(void);
void tcpDyadUpdate(void);
bool* tcpGetUsed(void);
tcpPort_t* tcpGetPool(void);

extern const char *sitlBindAddress;
extern int sitlPortOffset; // Defined in sitl.c, INSTANCE_PORT_STRIDE * --instance: added to the TCP port of each UART
