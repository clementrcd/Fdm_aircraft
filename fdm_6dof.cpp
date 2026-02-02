#include "include/fdm_6dof.h"

FdmResult fdm_integrate(const Aircraft& aircraft, double t0, double tf, double dt, const StateVector& x0, std::function<ControlVector(double)> controls) 
{
    
    FdmResult result;

    result.time.reserve(static_cast<size_t>((tf - t0) / dt) + 1);
    result.states.reserve(result.time.capacity());
    
    StateVector x = x0;
    double t = t0;
    
    result.time.push_back(t);
    result.states.push_back(x);
    
    while (t < tf) {

        ControlVector u = controls(t);
        StateVector k1 = aircraft.derivatives(t, x, u) * dt;
        StateVector k2 = aircraft.derivatives(t + dt/2, x + k1/2, u) * dt;
        StateVector k3 = aircraft.derivatives(t + dt/2, x + k2/2, u) * dt;
        StateVector k4 = aircraft.derivatives(t + dt, x + k3, u) * dt;
        
        x = x + (k1 + 2*k2 + 2*k3 + k4) / 6.0;
        t += dt;
        
        result.time.push_back(t);
        result.states.push_back(x);

    }
    
    return result;
}
