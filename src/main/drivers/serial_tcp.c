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

/*
 * Authors:
 * Dominic Clifton - Serial port abstraction, Separation of common STM32 code for cleanflight, various cleanups.
 * Hamasaki/Timecop - Initial baseflight code
*/
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <sched.h>

#include "platform.h"

#include "build/build_config.h"

#include "common/utils.h"

#include "io/serial.h"
#include "serial_tcp.h"
#include "serial_uart.h"

#define BASE_PORT (5760 + sitlPortOffset)

static const struct serialPortVTable tcpVTable; // Forward
static void tcpSendOutput(void);
static tcpPort_t tcpSerialPorts[SERIAL_PORT_COUNT];
static bool tcpPortInitialized[SERIAL_PORT_COUNT];
// set once serTcpOpen has set up the port's buffers
static bool tcpPortOpen[SERIAL_PORT_COUNT];
static bool tcpStart = false;
static pthread_mutex_t tcpDyadMutex = PTHREAD_MUTEX_INITIALIZER;
// threads blocked in tcpDyadLock
static int tcpDyadWaiters = 0;

void tcpDyadLock(void)
{
    __atomic_add_fetch(&tcpDyadWaiters, 1, __ATOMIC_ACQ_REL);
    pthread_mutex_lock(&tcpDyadMutex);
    __atomic_sub_fetch(&tcpDyadWaiters, 1, __ATOMIC_ACQ_REL);
}

void tcpDyadUnlock(void)
{
    pthread_mutex_unlock(&tcpDyadMutex);
}

// Hands the UARTs' output to dyad, then one dyad_update (a select of up to
// dyad_setUpdateTimeout), under the lock.
// The TCP thread calls this in a tight loop, and a mutex is not fair: it
// re-took the lock before the woken main thread could, so opening the UART
// listener waited seconds, sometimes for good, and the SITL never listened.
// So it waits here while another thread wants the lock.
void tcpDyadUpdate(void)
{
    pthread_mutex_lock(&tcpDyadMutex);
    tcpSendOutput();
    dyad_update();
    pthread_mutex_unlock(&tcpDyadMutex);
    while (__atomic_load_n(&tcpDyadWaiters, __ATOMIC_ACQUIRE) > 0) {
        sched_yield();
    }
}

bool tcpIsStart(void)
{
    return tcpStart;
}

static void onData(dyad_Event *e)
{
    tcpPort_t* s = (tcpPort_t*)(e->udata);
    tcpDataIn(s, (uint8_t*)e->data, e->size);
}

static void onClose(dyad_Event *e)
{
    tcpPort_t* s = (tcpPort_t*)(e->udata);
    s->clientCount--;
    s->conn = NULL;
    fprintf(stderr, "[CLS]UART%u: %d,%d\n", s->id + 1U, s->connected, s->clientCount);
    if (s->clientCount == 0) {
        s->connected = false;
    }
}

static void onAccept(dyad_Event *e)
{
    tcpPort_t* s = (tcpPort_t*)(e->udata);
    fprintf(stderr, "New connection on UART%u, %d\n", s->id + 1U, s->clientCount);

    s->connected = true;
    if (s->clientCount > 0) {
        dyad_close(e->remote);
        return;
    }
    s->clientCount++;
    fprintf(stderr, "[NEW]UART%u: %d,%d\n", s->id + 1U, s->connected, s->clientCount);
    s->conn = e->remote;
    dyad_setNoDelay(e->remote, 1);
    dyad_setTimeout(e->remote, 120);
    dyad_addListener(e->remote, DYAD_EVENT_DATA, onData, e->udata);
    dyad_addListener(e->remote, DYAD_EVENT_CLOSE, onClose, e->udata);
}

static tcpPort_t* tcpReconfigure(tcpPort_t *s, int id)
{
    if (tcpPortInitialized[id]) {
        fprintf(stderr, "port is already initialized!\n");
        return s;
    }

    if (pthread_mutex_init(&s->txLock, NULL) != 0) {
        fprintf(stderr, "TX mutex init failed - %d\n", errno);
        // TODO: clean up & re-init
        return NULL;
    }

    if (pthread_mutex_init(&s->rxLock, NULL) != 0) {
        fprintf(stderr, "RX mutex init failed - %d\n", errno);
        // TODO: clean up & re-init
        return NULL;
    }

    tcpStart = true;
    tcpPortInitialized[id] = true;

    s->connected = false;
    s->clientCount = 0;
    s->id = id;
    s->conn = NULL;
    // A new stream starts CLOSED, and dyad_update's destroyClosedStreams
    // frees CLOSED streams: unguarded, the TCP thread could free the
    // listener before dyad_listenEx, or lose it from the list, and the UART
    // never accepts a connection.
    tcpDyadLock();
    s->serv = dyad_newStream();
    dyad_setNoDelay(s->serv, 1);
    dyad_addListener(s->serv, DYAD_EVENT_ACCEPT, onAccept, s);
    const int listenResult = dyad_listenEx(s->serv, sitlBindAddress, BASE_PORT + id + 1, 10);
    tcpDyadUnlock();

    if (listenResult == 0) {
        fprintf(stderr, "bind port %u for UART%u\n", (unsigned)BASE_PORT + id + 1, (unsigned)id + 1);
    } else {
        fprintf(stderr, "bind port %u for UART%u failed!!\n", (unsigned)BASE_PORT + id + 1, (unsigned)id + 1);
    }
    return s;
}

serialPort_t *uartOpen(serialPortIdentifier_e identifier, serialReceiveCallbackPtr rxCallback, void *rxCallbackData, uint32_t baudRate, portMode_e mode, portOptions_e options)
{
    tcpPort_t *s = NULL;

    int id = findSerialPortIndexByIdentifier(identifier);

    if (id >= 0 && id < (int)ARRAYLEN(tcpSerialPorts)) {
        tcpSerialPorts[id].port.rxCallbackData = rxCallbackData;
        tcpSerialPorts[id].port.rxCallback = rxCallback;
        s = tcpReconfigure(&tcpSerialPorts[id], id);
    }

    if (!s) {
        return NULL;
    }

    s->port.vTable = &tcpVTable;

    // common serial initialisation code should move to serialPort::init()
    // the TCP thread may already be using the buffers of a port opened again
    pthread_mutex_lock(&s->rxLock);
    s->port.rxBufferHead = s->port.rxBufferTail = 0;
    s->port.rxBufferSize = RX_BUFFER_SIZE;
    s->port.rxBuffer = s->rxBuffer;
    pthread_mutex_unlock(&s->rxLock);

    pthread_mutex_lock(&s->txLock);
    s->port.txBufferHead = s->port.txBufferTail = 0;
    s->port.txBufferSize = TX_BUFFER_SIZE;
    s->port.txBuffer = s->txBuffer;
    pthread_mutex_unlock(&s->txLock);

    s->port.mode = mode;
    s->port.baudRate = baudRate;
    s->port.options = options;

    __atomic_store_n(&tcpPortOpen[id], true, __ATOMIC_RELEASE);

    return (serialPort_t *)s;
}

static uint32_t tcpTotalRxBytesWaiting(const serialPort_t *instance)
{
    tcpPort_t *s = (tcpPort_t*)instance;
    uint32_t count;
    pthread_mutex_lock(&s->rxLock);
    if (s->port.rxBufferHead >= s->port.rxBufferTail) {
        count = s->port.rxBufferHead - s->port.rxBufferTail;
    } else {
        count = s->port.rxBufferSize + s->port.rxBufferHead - s->port.rxBufferTail;
    }
    pthread_mutex_unlock(&s->rxLock);

    return count;
}

static uint32_t tcpTotalTxBytesFree(const serialPort_t *instance)
{
    tcpPort_t *s = (tcpPort_t*)instance;
    uint32_t bytesUsed;

    pthread_mutex_lock(&s->txLock);
    if (s->port.txBufferHead >= s->port.txBufferTail) {
        bytesUsed = s->port.txBufferHead - s->port.txBufferTail;
    } else {
        bytesUsed = s->port.txBufferSize + s->port.txBufferHead - s->port.txBufferTail;
    }
    uint32_t bytesFree = (s->port.txBufferSize - 1) - bytesUsed;
    pthread_mutex_unlock(&s->txLock);

    return bytesFree;
}

static bool isTcpTransmitBufferEmpty(const serialPort_t *instance)
{
    tcpPort_t *s = (tcpPort_t *)instance;
    pthread_mutex_lock(&s->txLock);
    bool isEmpty = s->port.txBufferTail == s->port.txBufferHead;
    pthread_mutex_unlock(&s->txLock);
    return isEmpty;
}

static uint8_t tcpRead(serialPort_t *instance)
{
    uint8_t ch;
    tcpPort_t *s = (tcpPort_t *)instance;
    pthread_mutex_lock(&s->rxLock);

    ch = s->port.rxBuffer[s->port.rxBufferTail];
    if (s->port.rxBufferTail + 1 >= s->port.rxBufferSize) {
        s->port.rxBufferTail = 0;
    } else {
        s->port.rxBufferTail++;
    }
    pthread_mutex_unlock(&s->rxLock);

    return ch;
}

static void tcpWrite(serialPort_t *instance, uint8_t ch)
{
    tcpPort_t *s = (tcpPort_t *)instance;
    pthread_mutex_lock(&s->txLock);

    s->port.txBuffer[s->port.txBufferHead] = ch;
    if (s->port.txBufferHead + 1 >= s->port.txBufferSize) {
        s->port.txBufferHead = 0;
    } else {
        s->port.txBufferHead++;
    }
    pthread_mutex_unlock(&s->txLock);
}

static void tcpDataOut(tcpPort_t *instance)
{
    tcpPort_t *s = (tcpPort_t *)instance;
    pthread_mutex_lock(&s->txLock);
    if (s->conn == NULL) {
        // Nothing would drain the buffer without a client, so it would stay full
        s->port.txBufferTail = s->port.txBufferHead;
        pthread_mutex_unlock(&s->txLock);
        return;
    }

    if (s->port.txBufferHead < s->port.txBufferTail) {
        // send data till end of buffer
        int chunk = s->port.txBufferSize - s->port.txBufferTail;
        dyad_write(s->conn, (const void *)&s->port.txBuffer[s->port.txBufferTail], chunk);
        s->port.txBufferTail = 0;
    }
    int chunk = s->port.txBufferHead - s->port.txBufferTail;
    if (chunk)
        dyad_write(s->conn, (const void*)&s->port.txBuffer[s->port.txBufferTail], chunk);
    s->port.txBufferTail = s->port.txBufferHead;

    pthread_mutex_unlock(&s->txLock);
}

static void tcpSendOutput(void)
{
    for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
        if (__atomic_load_n(&tcpPortOpen[i], __ATOMIC_ACQUIRE)) {
            tcpDataOut(&tcpSerialPorts[i]);
        }
    }
}

void tcpDataIn(tcpPort_t *instance, uint8_t* ch, int size)
{
    tcpPort_t *s = (tcpPort_t *)instance;

    const serialReceiveCallbackPtr rxCallback = s->port.rxCallback;
    if (rxCallback) {
        void *rxCallbackData = s->port.rxCallbackData;
        while (size--) {
            rxCallback(*(ch++), rxCallbackData);
        }
        return;
    }

    pthread_mutex_lock(&s->rxLock);

    while (size--) {
//        printf("%c", *ch);
        s->port.rxBuffer[s->port.rxBufferHead] = *(ch++);
        if (s->port.rxBufferHead + 1 >= s->port.rxBufferSize) {
            s->port.rxBufferHead = 0;
        } else {
            s->port.rxBufferHead++;
        }
    }
    pthread_mutex_unlock(&s->rxLock);
//    printf("\n");
}

static const struct serialPortVTable tcpVTable = {
        .serialWrite = tcpWrite,
        .serialTotalRxWaiting = tcpTotalRxBytesWaiting,
        .serialTotalTxFree = tcpTotalTxBytesFree,
        .serialRead = tcpRead,
        .serialSetBaudRate = NULL,
        .isSerialTransmitBufferEmpty = isTcpTransmitBufferEmpty,
        .setMode = NULL,
        .setCtrlLineStateCb = NULL,
        .setBaudRateCb = NULL,
        .writeBuf = NULL,
        .beginWrite = NULL,
        .endWrite = NULL,
};
