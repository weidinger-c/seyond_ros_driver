/**********************************************************************************************************************
Copyright (c) 2025 Seyond
All rights reserved

By downloading, copying, installing or using the software you agree to this license. If you do not agree to this
license, do not download, install, copy or use the software.

License Agreement
For Seyond LiDAR SDK Library
(2-clause BSD License)

Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following
disclaimer in the documentation and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
**********************************************************************************************************************/

#pragma once
#include <pcl/point_types.h>

namespace seyond {

struct EIGEN_ALIGN16 PointXYZIT {
  PCL_ADD_POINT4D;
  std::uint32_t timestamp;
  float intensity;
  // Signed range of the 2nd return minus range of this (1st) return, in meters.
  // Only valid if has_2nd_return == 1, otherwise 0. Negative values are possible
  // (in "2 strongest" mode the 2nd return can be closer than the 1st).
  float dist_2nd_return;
  std::uint8_t flags;
  std::uint8_t elongation;
  std::uint16_t scan_id;
  std::uint16_t scan_idx;
  std::uint8_t has_2nd_return;  // 1: this beam also has a 2nd return (see dist_2nd_return)
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}  // namespace seyond

POINT_CLOUD_REGISTER_POINT_STRUCT(
    seyond::PointXYZIT,
    (float, x, x)(float, y, y)(float, z, z)
    (std::uint32_t, timestamp, timestamp)
    (float, intensity, intensity)
    (float, dist_2nd_return, dist_2nd_return)
    (std::uint8_t, flags, flags)
    (std::uint8_t, elongation, elongation)
    (std::uint16_t, scan_id, scan_id)
    (std::uint16_t, scan_idx, scan_idx)
    (std::uint8_t, has_2nd_return, has_2nd_return))
