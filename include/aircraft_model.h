// INCLUDE 

#include <eigen3/Eigen/Dense>
#include <yaml-cpp/yaml.h>
#include <vector> 
#include <fstream>

// STRUCTURE DEFINITION

using State = Eigen::VectorXd;              // state of the aircraft : Xned, Vb, Euler Angles, Omega : 12x1

using Control = Eigen::Vector4d;            // control of the aircraft : de, da, dr, dt : elevator, ailerons, rudder, throttle

struct AircraftParam{

    double S, m, g, rho;
    Eigen::Matrix3d I;
    double Cl_alpha, Cd0, Cy_beta;
    double Cl_p, Cm_alpha, Cn_r;

};

// AIRCRAFT CLASS

class Aircraft {

    public:

    Aircraft() = default;

        // functions

    void load_param(const std::string& yaml_file);

    State compute(double t, const State& state, const Control& control);   // Compute the fdm

    const AircraftParam& getParam() const {return param; }

    private:
        AircraftParam param;
        Eigen::Matrix3d Rbe(double phi, double theta, double psi) const;    // BODY to EARTH
        double alpha(double u, double w) const;
        double beta(double u, double v, double w) const; 

}
;