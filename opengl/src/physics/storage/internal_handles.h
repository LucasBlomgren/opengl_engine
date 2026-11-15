#pragma once

#include "physics/public/handles.h"

namespace physics::internal {

struct MotionStateTag;
struct SleepStateTag;
struct CompoundTag;
struct HullShapeTag;

using MotionStateHandle = HandleT<MotionStateTag>;
using SleepStateHandle = HandleT<SleepStateTag>;
using CompoundHandle = HandleT<CompoundTag>;
using HullShapeHandle = HandleT<HullShapeTag>;

}