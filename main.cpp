#include "include/fdm_6dof.h"
#include <iostream>
#include <iomanip>
#include <fstream>

int main(int argc, char* argv[]) {
    std::string config = "data/aircraft.yaml";
    std::string scenario = "straight";
    double duration = 10.0;
    double dt = 0.01;
    std::string output = "flight.csv";
    
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--config" && i+1 < argc) config = argv[++i];
        if (arg == "--scenario" && i+1 < argc) scenario = argv[++i];
        if (arg == "--duration" && i+1 < argc) duration = std::stod(argv[++i]);
        if (arg == "--dt" && i+1 < argc) dt = std::stod(argv[++i]);
        if (arg == "--output" && i+1 < argc) output = argv[++i];
    }
    
    Aircraft aircraft;
    aircraft.load_param(config);
    
    
    State x0(12);

    x0 << 0, 0, -100, 50, 0, 0, 0, 0, 0, 0, 0, 0;  // Initial state: level flight 100m altitude and speed at 50m/s
    

    // CONTROLS

    auto controls = [](double t) -> Control {
        Control u(4);
        u << 0.0, 0.0, 0.0, 0.8;  
        return u;
    };
    
    // COMPUTE FDM

    auto result = fdm_integrate(aircraft, 0.0, duration, dt, x0, controls);
    


    // Write outpput CSV Format

    std::ofstream csv(output);
    csv << "t,x,y,z,u,v,w,phi,theta,psi,p,q,r\n";
    for (size_t i = 0; i < result.time.size(); ++i) {
        csv << std::fixed << std::setprecision(6)
            << result.time[i] << ",";
        for (int j = 0; j < 12; ++j) {
            csv << result.states[i](j);
            if (j < 11) csv << ",";
        }
        csv << "\n";
    }
    
    std::cout << "Simulation complete. Output: " << output 
              << " (" << result.states.size() << " steps)\n";

    return 0;
}
