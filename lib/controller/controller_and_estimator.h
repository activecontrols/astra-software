#pragma once

#include "astra_structs.h"
#include "matlab_funcs.h"

namespace ControllerAndEstimator {
extern Matrix15_15 Flight_P;
extern Vector19 x_est;

extern bool relog_state; // flag that is set whenever the controller wants it's entire state to be re-logged

void init_controller_and_estimator_constants();
Controller_Output get_controller_output(Controller_Input ci, float ideal_dT, float loop_dT, Controller_Internals *cs);
}; // namespace ControllerAndEstimator
