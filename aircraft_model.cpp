#include "include/aircraft_model.h"
#include <iostream>

void Aircraft::load_param(const std::string& yaml_file) {

    YAML::Node config = YAML::LoadFile(yaml_file);

    param.S = config["wing_area_S"].as<double>();
    param.m = config["mass"].as<double>();
    param.g = config["g"].as<double>();
    param.rho = config["rho"].as<double>();
    
    param.Cl_alpha = config["Cl_alpha"].as<double>();
    param.Cd0 = config["Cd0"].as<double>();
    param.Cy_beta = config["Cy_beta"].as<double>();
    
    param.I << config["Ixx"].as<double>(), 0, 0,
                     0, config["Iyy"].as<double>(), 0,
                     0, 0, config["Izz"].as<double>();
}

State Aircraft::compute(double t, const State& state, const Control& control) {
    
    State xdot(12);
    
    // Xned : Earth frame

    double x=state(0); 
    double y=state(1);
    double z=state(2);

    // Vb : Body frame

    double u_b=state(3); 
    double v_b=state(4); 
    double w_b=state(5);  
    
    // Euler angles

    double phi=state(6);
    double theta=state(7);
    double psi=state(8);

    // Omega : Angular velocity

    double p=state(9);
    double q=state(10); 
    double r=state(11);
    
    double V = std::sqrt(u_b*u_b + v_b*v_b + w_b*w_b);

    double alpha = this->alpha(u_b, w_b); // AOA

    double beta = this->beta(v_b, u_b, w_b); // AOS
    
    // Compute Aerodynamic Forces

    double qdyn = 0.5 * param.rho * V * V;
    double Cl = param.Cl_alpha * alpha;
    double Cd = param.Cd0;
    double Cy = param.Cy_beta * beta;
    
    Eigen::Vector3d F_aero;

    F_aero(0) = -qdyn * param.S * Cd;
    F_aero(1) = qdyn * param.S * Cy;
    F_aero(2) = qdyn * param.S * Cl;
    
    // Thrust

    double thrust = 1000.0 * control(3);  // Max Thrust = 1000N
    
    Eigen::Vector3d F_thrust = {thrust, 0, 0}; // Unilateral force

    Eigen::Vector3d F_grav = {0, 0, param.m * param.g};
    
    Eigen::Vector3d F_total = F_aero + F_thrust ;  
    
    Eigen::Matrix3d Rbe = this->Rbe(phi, theta, psi);

    Eigen::Vector3d accel_earth = Rbe * (F_total / param.m);
    

    // ------------ NEW STATE ------------

    // Acceleration

    xdot(0) = accel_earth(0);
    xdot(1) = accel_earth(1);
    xdot(2) = accel_earth(2);
    
    // Velocity

    xdot(3) = r*v_b - q*w_b + F_total(0)/ param.m;
    xdot(4) = p*w_b - r*u_b + F_total(1)/ param.m;
    xdot(5) = q*u_b - p*v_b + F_total(2)/ param.m;
    
    // Euler rates
    xdot(6) = p + (q*sin(phi) + r*cos(phi))*tan(theta);
    xdot(7) = q*cos(phi) - r*sin(phi);
    xdot(8) = (q*sin(phi) + r*cos(phi))/cos(theta);
    
    // Angular velocity TBC

    Eigen::Vector3d omega = {p, q, r};
    xdot.tail<3>() = param.I.inverse() * omega.cross(param.I * omega);
    
    return xdot;
}

double Aircraft::alpha(double u, double w) const {

    return std::atan2(w, u); // Compute AOA

}

double Aircraft::beta(double v, double u, double w) const {

    double V = std::sqrt(u*u + v*v + w*w); // COmpute AOS
    return std::asin(v / V);

}

Eigen::Matrix3d Aircraft::Rbe(double phi, double theta, double psi) const {
    
    Eigen::Matrix3d R;

    double cp = cos(phi), sp = sin(phi);
    double ct = cos(theta), st = sin(theta);
    double cy = cos(psi), sy = sin(psi);
    
    R << ct*cy, sp*st*cy-cp*ct*sy, cp*st*cy+sp*ct*sy,
         ct*sy, sp*st*sy+cp*ct*cy, cp*st*sy-sp*ct*cy,
         -st,    sp*ct,           cp*ct;

    return R;
}