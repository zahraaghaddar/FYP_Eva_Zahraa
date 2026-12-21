#include <iostream>

#include "robots/catoms3D/catoms3DSimulator.h"
#include "AutonomousAssembly.h"

using namespace Catoms3D;

int main(int argc, char **argv) {
    std::cout << "Starting observation-driven Catoms3D assembly...\n"
              << "Motion mode: native Catoms3D pivot rotations only; every "
                 "primitive is authorized by messages over a real physical "
                 "neighbor interface.\n"
              << "No application-level position reassignment or interpolated "
                 "dimer translation is used after startup."
              << std::endl;
    createSimulator(argc, argv,
                    AutonomousAssembly::buildNewBlockCode);
    const int outcome=AutonomousAssembly::exitStatus();
    deleteSimulator();
    return outcome;
}
