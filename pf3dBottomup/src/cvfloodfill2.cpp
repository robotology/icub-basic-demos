/*M///////////////////////////////////////////////////////////////////////////////////////
//
//  IMPORTANT: READ BEFORE DOWNLOADING, COPYING, INSTALLING OR USING.
//
//  By downloading, copying, installing or using the software you agree to this license.
//  If you do not agree to this license, do not download, install,
//  copy or use the software.
//
//
//                        Intel License Agreement
//                For Open Source Computer Vision Library
//
// Copyright (C) 2000, Intel Corporation, all rights reserved.
// Third party copyrights are property of their respective owners.
//
// Redistribution and use in source and binary forms, with or without modification,
// are permitted provided that the following conditions are met:
//
//   * Redistribution's of source code must retain the above copyright notice,
//     this list of conditions and the following disclaimer.
//
//   * Redistribution's in binary form must reproduce the above copyright notice,
//     this list of conditions and the following disclaimer in the documentation
//     and/or other materials provided with the distribution.
//
//   * The name of Intel Corporation may not be used to endorse or promote products
//     derived from this software without specific prior written permission.
//
// This software is provided by the copyright holders and contributors "as is" and
// any express or implied warranties, including, but not limited to, the implied
// warranties of merchantability and fitness for a particular purpose are disclaimed.
// In no event shall the Intel Corporation or contributors be liable for any direct,
// indirect, incidental, special, exemplary, or consequential damages
// (including, but not limited to, procurement of substitute goods or services;
// loss of use, data, or profits; or business interruption) however caused
// and on any theory of liability, whether in contract, strict liability,
// or tort (including negligence or otherwise) arising in any way out of
// the use of this software, even if advised of the possibility of such damage.
//
//M*/

// Adaptive threshold changes by Martim Brandao.

#include <opencv2/core.hpp>

#include <cmath>
#include <deque>

namespace
{
struct Segment
{
    int row;
    int left;
    int right;
    int previousLeft;
    int previousRight;
    int direction;
};

struct AdaptiveThreshold
{
    float seed;
    float interval;
    double sum = 0;
    double squaredSum = 0;
    double count = 0;

    bool accepts(float pixel) const
    {
        return std::abs(pixel - seed) <= interval;
    }

    void include(float pixel)
    {
        const double value = pixel;
        sum += value;
        squaredSum += value * value;
        ++count;

        const double mean = sum / count;
        const double deviation = std::sqrt(squaredSum / count - mean * mean);
        const double threshold = seed - mean * (1 + 0.5 * (deviation / 128 - 1));
        interval = static_cast<float>(0.9 * interval + (1 - 0.9) * threshold);
    }
};
}

void adaptiveFloodFill(const cv::Mat& image, cv::Point seed, float threshold, cv::Mat& mask)
{
    const auto* pixels = image.ptr<float>(seed.y);
    auto* marked = mask.ptr<uchar>(seed.y + 1) + 1;
    if (marked[seed.x]) {
        return;
    }

    constexpr uchar maskValue = 255;
    AdaptiveThreshold adaptive{pixels[seed.x], threshold};
    int left = seed.x;
    int right = seed.x;
    marked[seed.x] = maskValue;
    while (!marked[right + 1] && adaptive.accepts(pixels[right + 1])) {
        adaptive.include(pixels[++right]);
        marked[right] = maskValue;
    }
    while (!marked[left - 1] && adaptive.accepts(pixels[left - 1])) {
        adaptive.include(pixels[--left]);
        marked[left] = maskValue;
    }

    std::deque<Segment> pending{{seed.y, left, right, right + 1, right, 1}};
    while (!pending.empty()) {
        const Segment segment = pending.front();
        pending.pop_front();

        // Visit the opposite row, then the portions that extend beyond the parent segment.
        const int directions[] = {-segment.direction, segment.direction, segment.direction};
        const int starts[] = {segment.left, segment.left, segment.previousRight + 1};
        const int ends[] = {segment.right, segment.previousLeft - 1, segment.right};
        for (int neighbor = 0; neighbor < 3; ++neighbor) {
            const int direction = directions[neighbor];
            const int row = segment.row + direction;
            if (row < 0 || row >= image.rows) {
                continue;
            }

            pixels = image.ptr<float>(row);
            marked = mask.ptr<uchar>(row + 1) + 1;
            for (int col = starts[neighbor]; col <= ends[neighbor]; ++col) {
                if (marked[col] || !adaptive.accepts(pixels[col])) {
                    continue;
                }

                marked[col] = maskValue;
                int first = col;
                while (!marked[--first] && adaptive.accepts(pixels[first])) {
                    marked[first] = maskValue;
                    adaptive.include(pixels[first]);
                }
                while (!marked[++col] && adaptive.accepts(pixels[col])) {
                    marked[col] = maskValue;
                    adaptive.include(pixels[col]);
                }
                pending.push_back({row, first + 1, col - 1, segment.left, segment.right, -direction});
            }
        }
    }
}
