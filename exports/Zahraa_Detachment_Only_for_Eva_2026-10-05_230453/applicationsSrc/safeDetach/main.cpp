#include "safeDetach.h"
int main(int argc, char** argv) {
    try {
        Catoms3D::createSimulator(argc, argv, SafeDetach::SafeDetachCode::buildNewBlockCode);
        const bool ok = SafeDetach::controller.phase == SafeDetach::Controller::Phase::Complete;
        BaseSimulator::deleteSimulator();
        return ok ? 0 : 2;
    } catch (const std::exception& error) {
        std::cerr << "[SAFE_DETACH] CONFIG_OR_SIMULATOR_ERROR " << error.what() << std::endl;
        return 2;
    }
}
