// Prints x, y, z and the largest ball-joint angle [deg] for a grid of cup positions; the angle is empty
// where an arm or a ball joint is past its limit. Used by scripts/plot_workspace.py.
#include <cmath>
#include <cstdlib>
#include <iostream>

#include "delta_motion/kinematics.hpp"

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "usage: workspace_map <delta_geometry.yaml> <z> [z ...]\n";
    return 1;
  }
  const delta_motion::Kinematics kin(delta_motion::loadGeometry(argv[1]));
  const auto & g = kin.geometry();
  std::cout << "x,y,z,ball_angle\n";
  for (int k = 2; k < argc; ++k) {
    const double z = std::atof(argv[k]);
    for (int i = -110; i <= 110; ++i) {
      for (int j = -110; j <= 110; ++j) {
        const Eigen::Vector3d tip(i * 0.005, j * 0.005, z);
        std::cout << tip.x() << ',' << tip.y() << ',' << z << ',';
        const auto arms = kin.inverse(tip);
        if (arms && arms->minCoeff() >= g.arm_lower && arms->maxCoeff() <= g.arm_upper) {
          const double angle = kin.ballAngles(tip).cwiseAbs().maxCoeff();
          if (angle <= g.ball_max) {std::cout << angle * 180.0 / M_PI;}
        }
        std::cout << '\n';
      }
    }
  }
  return 0;
}
