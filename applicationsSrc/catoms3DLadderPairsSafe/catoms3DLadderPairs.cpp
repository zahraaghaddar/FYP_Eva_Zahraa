#include <iostream>

#include "robots/catoms3D/catoms3DSimulator.h"
#include "catoms3DLadderPairsBlockCode.h"

using namespace Catoms3D;

int main(int argc, char **argv) {
    std::cout << "Starting communication-gated 18-pair Catoms3D ladder...\n"
              << "Motion mode: native Catoms3D pivot rotations only; every "
                 "primitive is authorized by messages over a real physical "
                 "neighbor interface.\n"
              << "No application-level position reassignment or interpolated "
                 "dimer translation is used after startup."
              << std::endl;
    createSimulator(argc, argv,
                    Catoms3DLadderPairsBlockCode::buildNewBlockCode);
    const bool succeeded = Catoms3DLadderPairsBlockCode::runSucceeded();
    deleteSimulator();
    return succeeded ? 0 : 2;
}
