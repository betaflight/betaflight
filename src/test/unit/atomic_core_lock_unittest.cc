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

extern "C" {
#include "platform.h"
#include "build/atomic.h"
}

#include "gtest/gtest.h"

namespace {

int lockDepth;
int lockCalls;

class AtomicCoreLockTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        atomic_BASEPRI = 0;
        lockDepth = 0;
        lockCalls = 0;
    }

    void expectReleased(int expectedLockCalls)
    {
        EXPECT_EQ(expectedLockCalls, lockCalls);
        EXPECT_EQ(0, lockDepth);
        EXPECT_EQ(0, atomic_BASEPRI);
    }
};

void returnFromNestedBlock()
{
    ATOMIC_BLOCK(10) {
        ATOMIC_BLOCK(5) {
            return;
        }
    }
}

void returnFromNestedBlockNB()
{
    ATOMIC_BLOCK_NB(10) {
        ATOMIC_BLOCK_NB(5) {
            return;
        }
    }
}

TEST_F(AtomicCoreLockTest, LeavingInnerBlockKeepsOuterLock)
{
    ATOMIC_BLOCK(10) {
        EXPECT_EQ(1, lockDepth);
        ATOMIC_BLOCK(5) {
            EXPECT_EQ(2, lockDepth);
        }
        EXPECT_EQ(1, lockDepth);
        EXPECT_EQ(10, atomic_BASEPRI);
    }
    expectReleased(2);
}

TEST_F(AtomicCoreLockTest, LeavingInnerBlockKeepsOuterLockNB)
{
    ATOMIC_BLOCK_NB(10) {
        EXPECT_EQ(1, lockDepth);
        ATOMIC_BLOCK_NB(5) {
            EXPECT_EQ(2, lockDepth);
        }
        EXPECT_EQ(1, lockDepth);
        EXPECT_EQ(10, atomic_BASEPRI);
    }
    expectReleased(2);
}

TEST_F(AtomicCoreLockTest, ReturnReleasesEveryLevel)
{
    returnFromNestedBlock();
    expectReleased(2);

    returnFromNestedBlockNB();
    expectReleased(4);
}

TEST_F(AtomicCoreLockTest, BreakReleasesLock)
{
    ATOMIC_BLOCK(10) {
        break;
    }
    expectReleased(1);

    ATOMIC_BLOCK_NB(10) {
        break;
    }
    expectReleased(2);
}

TEST_F(AtomicCoreLockTest, ContinueReleasesLock)
{
    ATOMIC_BLOCK(10) {
        continue;
    }
    expectReleased(1);

    ATOMIC_BLOCK_NB(10) {
        continue;
    }
    expectReleased(2);
}

} // namespace

extern "C" {

void atomicCoreLock(void)
{
    EXPECT_NE(0, atomic_BASEPRI);
    lockCalls++;
    lockDepth++;
}

void atomicCoreUnlock(void)
{
    EXPECT_NE(0, atomic_BASEPRI);
    EXPECT_GT(lockDepth, 0);
    lockDepth--;
}

} // extern "C"
