#include <core/GraphicalSimulationApp.h>
#include <core/ScenarioParser.h>
#include <core/SimulationManager.h>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

class RovcWorld final : public sf::SimulationManager {
public:
  explicit RovcWorld(const std::string &directory)
      : sf::SimulationManager(300), scene(directory + "rovc.scn") {}

  void BuildScenario() override {
    sf::ScenarioParser parser(this);
    if (!parser.Parse(scene) || !GetRobot("rovc") || GetRobot(1)) {
      throw std::runtime_error("Could not load the single rovc vehicle from " +
                               scene);
    }
    std::cout << "Loaded rovc in open water." << std::endl;
  }

private:
  std::string scene;
};

int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "Usage: rovc <scenario directory>\n";
    return 2;
  }
  const std::string directory = std::string(argv[1]) + "/";
  sf::RenderSettings render{};
  render.windowW = 1280;
  render.windowH = 720;
  sf::HelperSettings helpers{};
  helpers.showCoordSys = true;
  helpers.showSensors = false;
  helpers.showActuators = true;
  helpers.showForces = true;
  helpers.showFluidDynamics = false;
  helpers.showBulletDebugInfo = false;
  sf::GraphicalSimulationApp app("rovc", directory, render, helpers,
                                 std::make_unique<RovcWorld>(directory));
  app.Run();
}
