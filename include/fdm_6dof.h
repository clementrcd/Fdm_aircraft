#pragma once
#include "aircraft_model.h"
#include <vector>


// STRUCTURE

struct FdmResult {std::vector<double> time;std::vector<State> states;};


// FUNCTION

FdmResult fdm_integrate(const Aircraft& aircraft, double t0, double tf, double dt, const State& x0, std::function<Control(double)> controls);
