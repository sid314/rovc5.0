#include "rovc_control/thruster_allocator.hpp"
#include "rovc_control/vehicle_config.hpp"

#include <iostream>

using namespace rovc;

// int main() {
//     ThrusterAllocator allocator(config::B, config::B_inv, config::max_thrust);
//     Wrench tau;
//     // tau << 20, 0, 0, 0, 0, 0;
//     tau << 20, 10, 5, 1, 2, 3;
//     ThrusterForces forces = allocator.allocate(tau);
//     std::cout << forces.transpose() << std::endl;
//     Wrench reconstructed = allocator.computeWrench(forces);
//     double error = (tau - reconstructed).norm();
//     std::cout << error << std::endl;

//     return 0;
// }

int main() {
    double max_thrust = 0.0005 * 314.0 * 314.0;
    ThrusterAllocator allocator(config::B, config::B_inv, max_thrust);
    Wrench tau;
    // tau << 20, 0, 0, 0, 0, 0;
    tau << 20, 10, 5, 1, 2, 3;
    ThrusterForces forces = allocator.allocate(tau);
    std::cout << forces.transpose() << std::endl;
    Wrench reconstructed = allocator.computeWrench(forces);
    double error = (tau - reconstructed).norm();
    std::cout << error << std::endl;

    return 0;
}
