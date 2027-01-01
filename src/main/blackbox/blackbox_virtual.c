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
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <dirent.h>
#include <unistd.h>

#include "blackbox.h"
#include "common/maths.h"

#ifndef O_BINARY
#define O_BINARY 0
#endif

#define LOGFILE_PREFIX "LOG"
#define LOGFILE_SUFFIX "BFL"
#define NAME_BUFFER_LENGTH 13   //file name template: LOG00001.BFL, 13 = 12 symbols + \0

static FILE *blackboxVirtualFile = NULL;
static int32_t logFileNumber = 0;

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

void blackboxVirtualPutChar(uint8_t value)
{
    if (blackboxVirtualFile != NULL) {
        fputc(value, blackboxVirtualFile);
    }
}

void blackboxVirtualWrite(const uint8_t *buffer, uint32_t len)
{
    if (blackboxVirtualFile != NULL) {
        fwrite(buffer, len, 1, blackboxVirtualFile);
    }
}

bool blackboxVirtualFlush(void)
{
    if (blackboxVirtualFile != NULL) {
        fflush(blackboxVirtualFile);
        return true;
    } else {
        return false;
    }
}

bool blackboxVirtualOpen(void)
{
    if (blackboxVirtualFile != NULL) {
        return false;
    }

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
            return false;
        }

        blackboxVirtualFile = fdopen(fd, "wb");
        if (!blackboxVirtualFile) {
            close(fd);
            return false;
        }
        logFileNumber = number;
        return true;
    }
    return false;
}

bool blackboxVirtualBeginLog(void)
{
    return blackboxVirtualFile != NULL;
}

bool blackboxVirtualEndLog(void)
{
    if (blackboxVirtualFile != NULL) {
        fclose(blackboxVirtualFile);
        blackboxVirtualFile = NULL;
    }
    return true;
}

void blackboxVirtualClose(void)
{
    blackboxVirtualEndLog();
}

int32_t blackboxVirtualLogFileNumber(void)
{
    return logFileNumber;
}
