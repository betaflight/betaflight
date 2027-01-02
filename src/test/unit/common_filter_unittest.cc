/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdbool.h>

#include <limits.h>

#include <math.h>

extern "C" {
    #include "common/filter.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

TEST(FilterUnittest, TestPt1FilterInit)
{
    pt1Filter_t filter;
    pt1FilterInit(&filter, 0.0f);
    EXPECT_EQ(0, filter.k);

    pt1FilterInit(&filter, 1.0f);
    EXPECT_EQ(1.0, filter.k);
}

TEST(FilterUnittest, TestPt1FilterGain)
{
    EXPECT_FLOAT_EQ(0.999949, pt1FilterGain(100.0f, 31.25f));
    // handle cases over uint8_t boundary
    EXPECT_FLOAT_EQ(0.99998301, pt1FilterGain(300.0f, 31.25f));
}

TEST(FilterUnittest, TestPt1FilterApply)
{
    pt1Filter_t filter;
    pt1FilterInit(&filter, pt1FilterGain(100.0f, 31.25f));
    EXPECT_EQ(0, filter.state);

    pt1FilterApply(&filter, 1800.0f);
    EXPECT_FLOAT_EQ(1799.9083, filter.state);

    pt1FilterApply(&filter, -1800.0f);
    EXPECT_FLOAT_EQ(-1799.8165, filter.state);

    pt1FilterApply(&filter, -200.0f);
    EXPECT_FLOAT_EQ(-200.08142, filter.state);
}

TEST(FilterUnittest, TestSlewFilterInit)
{
    slewFilter_t filter;

    slewFilterInit(&filter, 0.0f, 0.0f);
    EXPECT_EQ(0, filter.state);
    EXPECT_EQ(0, filter.slewLimit);
    EXPECT_EQ(0, filter.threshold);

    slewFilterInit(&filter, 1800.0f, 1900.0f);
    EXPECT_EQ(0, filter.state);
    EXPECT_EQ(1800, filter.slewLimit);
    EXPECT_EQ(1900, filter.threshold);
}

TEST(FilterUnittest, TestSlewFilter)
{
    slewFilter_t filter;
    slewFilterInit(&filter, 2000.0f, 1900.0f);
    EXPECT_EQ(0, filter.state);
    EXPECT_EQ(2000, filter.slewLimit);
    EXPECT_EQ(1900, filter.threshold);

    slewFilterApply(&filter, 1800.0f);
    EXPECT_EQ(1800, filter.state);
    slewFilterApply(&filter, -1800.0f);
    EXPECT_EQ(-1800, filter.state);
    slewFilterApply(&filter, -200.0f);
    EXPECT_EQ(-200, filter.state);

    slewFilterApply(&filter, 1900.0f);
    EXPECT_EQ(1900, filter.state);
    slewFilterApply(&filter, -2000.0f);
    EXPECT_EQ(1900, filter.state);
    slewFilterApply(&filter, -200.0f);
    EXPECT_EQ(1900, filter.state);
    slewFilterApply(&filter, 1800.0f);
    EXPECT_EQ(1800, filter.state);
    slewFilterApply(&filter, -200.0f);
    EXPECT_EQ(-200, filter.state);

    slewFilterApply(&filter, -1900.0f);
    EXPECT_EQ(-1900, filter.state);
    slewFilterApply(&filter, 2000.0f);
    EXPECT_EQ(-1900, filter.state);
    slewFilterApply(&filter, 200.0f);
    EXPECT_EQ(-1900, filter.state);
    slewFilterApply(&filter, -1800.0f);
    EXPECT_EQ(-1800, filter.state);
    slewFilterApply(&filter, 200.0f);
    EXPECT_EQ(200, filter.state);
}

TEST(FilterUnittest, TestLaggedMovingAverage)
{
    float buf[4];
    laggedMovingAverage_t filter;

    // Until the window is full, the average uses only the samples received.
    laggedMovingAverageInit(&filter, 3, buf);
    EXPECT_FLOAT_EQ(3.0f, laggedMovingAverageUpdate(&filter, 3.0f));
    EXPECT_FLOAT_EQ(4.5f, laggedMovingAverageUpdate(&filter, 6.0f));
    EXPECT_FLOAT_EQ(6.0f, laggedMovingAverageUpdate(&filter, 9.0f));
    EXPECT_FLOAT_EQ(9.0f, laggedMovingAverageUpdate(&filter, 12.0f));

    // After the input returns to zero, rounding in the running sum must not stay.
    laggedMovingAverageInit(&filter, 4, buf);
    const float input[] = { 1000.1f, 0.3f, -777.7f, 12345.6f, 3.3f, -0.07f };
    for (unsigned i = 0; i < sizeof(input) / sizeof(input[0]); i++) {
        laggedMovingAverageUpdate(&filter, input[i]);
    }
    // The sum is rebuilt only at a wrap, so up to 2 * windowSize - 1 zero samples are necessary.
    float output = 1.0f;
    for (int i = 0; i < 2 * 4; i++) {
        output = laggedMovingAverageUpdate(&filter, 0.0f);
    }
    EXPECT_EQ(0.0f, output);
}
