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

#include "platform.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include "blackbox.h"
#include "blackbox_virtual.h"
#include "common/maths.h"

#ifndef O_BINARY
#define O_BINARY 0
#endif

#define LOGFILE_PREFIX "LOG"
#define LOGFILE_SUFFIX "BFL"
#define NAME_BUFFER_LENGTH 13   //file name template: LOG00001.BFL, 13 = 12 symbols + \0

// One producer (the flight loop) and one file writer. The producer can
// fill its free space without taking the mutex for every byte.
static uint8_t buffer[1024 * 1024];
static size_t writePos;
static size_t staged;    // Bytes the producer has not yet published.
static size_t freeSpace; // Lower bound until the next flush.
static bool logging;
static pthread_t writer;
static bool started;

// The mutex protects these fields. Never hold it during file I/O.
// queued includes the bytes in fwrite until fflush succeeds.
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t changed = PTHREAD_COND_INITIALIZER;
static size_t queued;
static int32_t logNumber;
static bool stopping;
static enum {
    LOG_IDLE,
    LOG_OPENING,
    LOG_READY,
    LOG_CLOSING,
    LOG_OVERFLOW,
    LOG_FAILED,
} state;

static unsigned findHighestLogNumber(void)
{
    unsigned highest = 0;
    // The scan is only a hint. MinGW can miss entries when the path is outside the ANSI code page.
    DIR *dir = opendir(".");
    if (!dir) {
        return 0;
    }

    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        if (strlen(entry->d_name) == NAME_BUFFER_LENGTH - 1
            && strncmp(entry->d_name, LOGFILE_PREFIX, strlen(LOGFILE_PREFIX)) == 0
            && strspn(entry->d_name + 3, "0123456789") == 5
            && strcmp(entry->d_name + 8, "." LOGFILE_SUFFIX) == 0) {
            highest = MAX((unsigned)atoi(entry->d_name + 3), highest);
        }
    }
    closedir(dir);
    return highest;
}

static FILE *openLog(int32_t *logFileNumber)
{
    unsigned number = findHighestLogNumber();
    for (unsigned attempt = 0; attempt < BLACKBOX_LOG_NUMBER_MAX; attempt++) {
        number = number % BLACKBOX_LOG_NUMBER_MAX + 1;
        char filename[NAME_BUFFER_LENGTH];
        snprintf(filename, sizeof(filename), LOGFILE_PREFIX "%05u." LOGFILE_SUFFIX, number);
        const int fd = open(filename, O_WRONLY | O_CREAT | O_EXCL | O_BINARY, 0666);
        if (fd < 0) {
            if (errno == EEXIST) {
                continue;
            }
            perror(filename);
            return NULL;
        }

        FILE *file = fdopen(fd, "wb");
        if (!file) {
            perror(filename);
            close(fd);
            return NULL;
        }
        *logFileNumber = number;
        return file;
    }

    fprintf(stderr, "Blackbox log number exhausted\n");
    return NULL;
}

static void *writeLogs(void *arg)
{
    UNUSED(arg);
    pthread_mutex_lock(&lock);
    for (;;) {
        while (state == LOG_IDLE && !stopping) {
            pthread_cond_wait(&changed, &lock);
        }
        if (stopping) {
            break;
        }

        int32_t number;
        pthread_mutex_unlock(&lock);
        FILE *file = openLog(&number);
        pthread_mutex_lock(&lock);
        if (!file) {
            state = LOG_FAILED;
            break;
        }
        logNumber = number;
        // Disarm can request a close while the file is still opening.
        if (state == LOG_OPENING) {
            state = LOG_READY;
        }

        size_t readPos = 0;
        while (queued || state == LOG_READY) {
            if (!queued) {
                pthread_cond_wait(&changed, &lock);
                continue;
            }
            const size_t count = MIN(queued, sizeof(buffer) - readPos);
            pthread_mutex_unlock(&lock);
            const bool ok = fwrite(buffer + readPos, 1, count, file) == count && fflush(file) == 0 && !ferror(file);
            if (!ok) {
                perror("Blackbox write");
            }
            pthread_mutex_lock(&lock);
            if (!ok) {
                state = LOG_FAILED;
                break;
            }
            readPos = (readPos + count) % sizeof(buffer);
            queued -= count;
        }

        const bool overflow = state == LOG_OVERFLOW;
        pthread_mutex_unlock(&lock);
        if (overflow) {
            fprintf(stderr, "Blackbox queue full, log incomplete\n");
        }
        const bool closed = fclose(file) == 0;
        if (!closed) {
            perror("Blackbox close");
        }
        pthread_mutex_lock(&lock);
        if (!closed || state == LOG_FAILED || overflow) {
            state = LOG_FAILED;
            break;
        }
        state = LOG_IDLE;
    }
    pthread_mutex_unlock(&lock);
    return NULL;
}

static void stopWriter(void)
{
    blackboxVirtualClose();
    pthread_mutex_lock(&lock);
    stopping = true;
    pthread_cond_signal(&changed);
    pthread_mutex_unlock(&lock);
    pthread_join(writer, NULL);
}

bool blackboxVirtualOpen(void)
{
    if (!blackboxVirtualIsWorking()) {
        return false;
    }
    if (!started) {
        const int error = pthread_create(&writer, NULL, writeLogs, NULL);
        if (error) {
            state = LOG_FAILED;
            fprintf(stderr, "Blackbox thread: %s\n", strerror(error));
            return false;
        }
        if (atexit(stopWriter) != 0) {
            stopWriter();
            state = LOG_FAILED;
            fprintf(stderr, "Blackbox cannot register exit handler\n");
            return false;
        }
        started = true;
    }
    return true;
}

bool blackboxVirtualBeginLog(void)
{
    if (!started || logging) {
        return false;
    }
    pthread_mutex_lock(&lock);
    if (state == LOG_IDLE) {
        state = LOG_OPENING;
        pthread_cond_signal(&changed);
    } else if (state == LOG_READY) {
        writePos = 0;
        staged = 0;
        freeSpace = sizeof(buffer);
        logging = true;
    }
    pthread_mutex_unlock(&lock);
    return logging;
}

bool blackboxVirtualFlush(void)
{
    pthread_mutex_lock(&lock);
    if (logging && staged) {
        queued += staged;
        staged = 0;
        pthread_cond_signal(&changed);
    }
    freeSpace = sizeof(buffer) - queued;
    const bool complete = state == LOG_IDLE || (state == LOG_READY && !queued);
    pthread_mutex_unlock(&lock);
    return complete;
}

void blackboxVirtualWrite(const uint8_t *data, uint32_t len)
{
    while (logging && len) {
        if (!freeSpace) {
            blackboxVirtualFlush();
            if (!freeSpace) {
                // The flight loop cannot wait for disk space. Stop this log
                // instead of silently dropping frames and resuming later.
                pthread_mutex_lock(&lock);
                if (state == LOG_READY) {
                    state = LOG_OVERFLOW;
                }
                pthread_cond_signal(&changed);
                pthread_mutex_unlock(&lock);
                logging = false;
                return;
            }
        }
        const size_t count = MIN(len, MIN(freeSpace, sizeof(buffer) - writePos));
        memcpy(buffer + writePos, data, count);
        writePos = (writePos + count) % sizeof(buffer);
        freeSpace -= count;
        staged += count;
        data += count;
        len -= count;
    }
}

void blackboxVirtualPutChar(uint8_t value)
{
    blackboxVirtualWrite(&value, 1);
}

bool blackboxVirtualEndLog(void)
{
    blackboxVirtualFlush();
    logging = false;
    pthread_mutex_lock(&lock);
    if (state == LOG_READY || state == LOG_OPENING) {
        state = LOG_CLOSING;
        pthread_cond_signal(&changed);
    }
    // End acknowledges the request. Flush reports completion after fclose.
    const bool accepted = state == LOG_IDLE || state == LOG_CLOSING;
    pthread_mutex_unlock(&lock);
    return accepted;
}

void blackboxVirtualClose(void)
{
    blackboxVirtualEndLog();
}

bool blackboxVirtualIsWorking(void)
{
    pthread_mutex_lock(&lock);
    const bool working = state != LOG_FAILED && state != LOG_OVERFLOW;
    pthread_mutex_unlock(&lock);
    return working;
}

int32_t blackboxVirtualLogFileNumber(void)
{
    pthread_mutex_lock(&lock);
    const int32_t number = logNumber;
    pthread_mutex_unlock(&lock);
    return number;
}
