#!/usr/bin/env bash
# Pass a robot_localization source checkout. No changes to the checkout are required.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
src="$(cd "$1" && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/angles" "$tmp/rclcpp" "$tmp/robot_localization"
# Substitute only ROS time types, angle normalization and disabled debug output.
cat > "$tmp/angles/angles.h" <<'CPP'
#pragma once
#include <cmath>
namespace angles {inline double normalize_angle(double a){double m=std::fmod(a+M_PI,2*M_PI);return m<=0?m+M_PI:m-M_PI;}}
CPP
cat > "$tmp/rclcpp/time.hpp" <<'CPP'
#pragma once
#include <cstdint>
#include <iomanip>
#include <cmath>
#include <sstream>
#define RCL_ROS_TIME 1
namespace rclcpp {
struct Duration{
 int64_t ns;
 Duration(int64_t n=0): ns(n){}
 Duration(int s,unsigned n): ns(int64_t(s)*1000000000+n){}
 static Duration from_seconds(double t){return Duration(llround(t*1e9));}
 int64_t nanoseconds()const{return ns;}
 bool operator>(Duration d)const{return ns>d.ns;}
 bool operator>=(Duration d)const{return ns>=d.ns;}
};
struct Time{
 int64_t ns;
 Time(int64_t n=0):ns(n){}
 Time(int s,unsigned n,int):ns(int64_t(s)*1000000000+n){}
 int64_t nanoseconds()const{return ns;}
 bool operator>(Time t)const{return ns>t.ns;}
 Duration operator-(Time t)const{return ns-t.ns;}
};
}
CPP
cat > "$tmp/robot_localization/filter_utilities.hpp" <<'CPP'
#pragma once
#include "rclcpp/time.hpp"
#define FB_DEBUG(msg)
namespace robot_localization{ namespace filter_utilities{inline double toSec(const rclcpp::Duration&d){return d.nanoseconds()/1.e9;}}}
CPP
: "${EIGEN_INCLUDE:=/usr/include/eigen3}"
g++ -O2 -std=c++17 -I"$tmp" -I"$src/include" -I"$EIGEN_INCLUDE" \
    "$src/src/ekf.cpp" "$src/src/filter_base.cpp" "$here/core.cpp" -o "$tmp/filter"
PYTHONPATH="$here/../../src/niihan_slam:$here/../../src/niihan_bringup" \
    python3 "$here/compare.py" "$tmp/filter"
