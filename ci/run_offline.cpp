// Runs the EKF on the bundled data file without the simulator.
// Reads each lidar (L) or radar (R) line, feeds it to FusionEKF,
// writes estimates and ground truth to a TSV and prints the RMSE.
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include "../FusionEKF.h"
#include "../tools.h"

using Eigen::VectorXd;

int main(int argc, char *argv[]) {
  const std::string in_path = argc > 1 ? argv[1] : "data/obj_pose-laser-radar-synthetic-input.txt";
  const std::string out_path = argc > 2 ? argv[2] : "results/ekf_output.tsv";
  std::ifstream in(in_path);
  std::ofstream out(out_path);
  if (!in || !out) { std::cerr << "cannot open input or output file\n"; return 1; }
  out << "sensor\test_px\test_py\test_vx\test_vy\tmeas_px\tmeas_py\tgt_px\tgt_py\tgt_vx\tgt_vy\n";

  FusionEKF fusion;
  Tools tools;
  std::vector<VectorXd> estimations, ground_truth;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream iss(line);
    std::string type;
    iss >> type;
    MeasurementPackage m;
    long long t;
    double mx = 0, my = 0;
    if (type == "L") {
      double px, py;
      iss >> px >> py >> t;
      m.sensor_type_ = MeasurementPackage::LASER;
      m.raw_measurements_ = VectorXd(2);
      m.raw_measurements_ << px, py;
      mx = px; my = py;
    } else if (type == "R") {
      double rho, phi, rho_dot;
      iss >> rho >> phi >> rho_dot >> t;
      m.sensor_type_ = MeasurementPackage::RADAR;
      m.raw_measurements_ = VectorXd(3);
      m.raw_measurements_ << rho, phi, rho_dot;
      mx = rho * std::cos(phi); my = rho * std::sin(phi);
    } else {
      continue;
    }
    m.timestamp_ = t;
    VectorXd gt(4);
    iss >> gt(0) >> gt(1) >> gt(2) >> gt(3);

    fusion.ProcessMeasurement(m);
    VectorXd est = fusion.ekf_.x_;
    estimations.push_back(est);
    ground_truth.push_back(gt);
    out << type << '\t' << est(0) << '\t' << est(1) << '\t' << est(2) << '\t' << est(3) << '\t'
        << mx << '\t' << my << '\t' << gt(0) << '\t' << gt(1) << '\t' << gt(2) << '\t' << gt(3) << '\n';
  }
  VectorXd rmse = tools.CalculateRMSE(estimations, ground_truth);
  std::cout << "measurements " << estimations.size() << "\n";
  std::cout << "rmse_px " << rmse(0) << "\nrmse_py " << rmse(1) << "\n"
            << "rmse_vx " << rmse(2) << "\nrmse_vy " << rmse(3) << "\n";
  return 0;
}
