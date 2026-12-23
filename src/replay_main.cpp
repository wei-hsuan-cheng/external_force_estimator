// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.
//
// Offline replay of external force estimators on recorded joint samples, with the parameter file of their
// controllers. Every estimator sees the same samples; the output has the exported state interfaces of each, plus the
// update time.
//
//   ros2 run external_force_estimator external_force_estimator_replay --params estimators.yaml
//     --input samples.csv --output-prefix out/run --estimator my_observer:momentum_observer
//     --estimator my_dkf:momentum_dkf
//
// samples.csv: a header, then one row per sample; column t [s] and, for every joint, <joint>.position,
// <joint>.velocity and <joint>.effort, in any order. The first row resets the estimators, as an activation does.
// Writes <output-prefix>_<controller>.csv per estimator: t, update_us, then the exported state interfaces.

#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "external_force_estimator/estimate_state_interfaces.hpp"
#include "external_force_estimator/external_force_estimator.hpp"

namespace
{

using external_force_estimator::ExternalForceEstimator;
namespace layout = external_force_estimator::estimate_interfaces;

struct Samples
{
  std::map<std::string, std::size_t> column;
  std::vector<std::vector<double>> rows;
};

std::vector<std::string> split(std::string line)
{
  if (!line.empty() && line.back() == '\r') {
    line.pop_back();
  }
  std::vector<std::string> cells;
  std::stringstream stream(line);
  std::string cell;
  while (std::getline(stream, cell, ',')) {
    cells.push_back(cell);
  }
  return cells;
}

Samples readSamples(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("Cannot read " + path + ".");
  }
  Samples samples;
  std::string line;
  std::getline(file, line);
  const auto header = split(line);
  for (std::size_t i = 0; i < header.size(); ++i) {
    samples.column[header[i]] = i;
  }
  while (std::getline(file, line)) {
    if (line.empty() || line == "\r") {
      continue;
    }
    std::vector<double> row;
    for (const auto & cell : split(line)) {
      row.push_back(std::stod(cell));
    }
    if (row.size() != header.size()) {
      throw std::runtime_error(path + " has a row of " + std::to_string(row.size()) + " values.");
    }
    samples.rows.push_back(std::move(row));
  }
  if (!samples.column.count("t") || samples.rows.empty()) {
    throw std::runtime_error(path + " needs a t column and at least one sample.");
  }
  return samples;
}

struct Replayed
{
  std::string controller;
  std::unique_ptr<ExternalForceEstimator> estimator;
  std::vector<std::size_t> position, velocity, effort;  // columns, in the order of the estimator's joints
  std::ofstream out;
};

std::size_t columnOf(const Samples & samples, const std::string & name)
{
  const auto it = samples.column.find(name);
  if (it == samples.column.end()) {
    throw std::runtime_error("The samples have no column " + name + ".");
  }
  return it->second;
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string params, input, prefix;
  std::vector<std::pair<std::string, std::string>> requested;
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string key = argv[i], value = argv[i + 1];
    if (key == "--params") {
      params = value;
    } else if (key == "--input") {
      input = value;
    } else if (key == "--output-prefix") {
      prefix = value;
    } else if (key == "--estimator") {
      const auto colon = value.find(':');
      if (colon == std::string::npos) {
        std::cerr << "--estimator takes <controller>:<estimator>, e.g. my_dkf:momentum_dkf\n";
        return 2;
      }
      requested.emplace_back(value.substr(0, colon), value.substr(colon + 1));
    } else {
      std::cerr << "Unknown argument " << key << "\n";
      return 2;
    }
  }
  if (params.empty() || input.empty() || prefix.empty() || requested.empty()) {
    std::cerr << "Usage: external_force_estimator_replay --params <yaml> --input <csv> --output-prefix <path> "
                 "--estimator <controller>:<estimator> [--estimator ...]\n";
    return 2;
  }

  rclcpp::init(1, argv);
  int status = 0;
  try {
    const Samples samples = readSamples(input);
    const std::size_t t_column = samples.column.at("t");
    std::vector<Replayed> replayed;
    for (const auto & [controller, name] : requested) {
      Replayed r;
      r.controller = controller;
      r.estimator = external_force_estimator::makeExternalForceEstimator(name);
      rclcpp::NodeOptions options;
      options.arguments({"--ros-args", "--params-file", params});
      const auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(controller, options);
      r.estimator->configure(node);
      for (const auto & joint : r.estimator->settings().joint_names) {
        r.position.push_back(columnOf(samples, joint + ".position"));
        r.velocity.push_back(columnOf(samples, joint + ".velocity"));
        r.effort.push_back(columnOf(samples, joint + ".effort"));
      }
      const std::string path = prefix + "_" + controller + ".csv";
      r.out.open(path);
      if (!r.out) {
        throw std::runtime_error("Cannot write " + path + ".");
      }
      r.out << "t,update_us";
      for (const auto & field :
        layout::names(r.estimator->settings().joint_names, r.estimator->providesCovariance()))
      {
        r.out << "," << field;
      }
      r.out << "\n" << std::setprecision(17);
      replayed.push_back(std::move(r));
    }

    for (auto & r : replayed) {
      const auto n = static_cast<Eigen::Index>(r.position.size());
      Eigen::VectorXd q(n), v(n), tau(n);
      std::vector<double> values(
        layout::names(r.estimator->settings().joint_names, r.estimator->providesCovariance()).size());
      external_force_estimator::ExternalWrenchEstimate estimate;
      double previous_t = 0.0;
      for (std::size_t k = 0; k < samples.rows.size(); ++k) {
        const auto & row = samples.rows[k];
        for (Eigen::Index j = 0; j < n; ++j) {
          q(j) = row[r.position[j]];
          v(j) = row[r.velocity[j]];
          tau(j) = row[r.effort[j]];
        }
        const double t = row[t_column];
        const auto start = std::chrono::steady_clock::now();
        if (k == 0) {
          r.estimator->reset(q, v, tau);
        } else {
          estimate = r.estimator->update(q, v, tau, t - previous_t);
        }
        const auto stop = std::chrono::steady_clock::now();
        previous_t = t;
        if (k == 0) {
          continue;
        }
        if (estimate.external_joint_torque_std.size() == 0 && r.estimator->providesCovariance()) {
          estimate.external_joint_torque_std = Eigen::VectorXd::Zero(n);
        }
        layout::pack(estimate, values, r.estimator->providesCovariance());
        r.out << t << "," << std::chrono::duration<double, std::micro>(stop - start).count();
        for (const double value : values) {
          r.out << "," << value;
        }
        r.out << "\n";
      }
      std::cout << r.controller << " (" << r.estimator->name() << "): " << samples.rows.size() - 1
                << " updates -> " << prefix << "_" << r.controller << ".csv\n";
    }
  } catch (const std::exception & e) {
    std::cerr << "external_force_estimator_replay: " << e.what() << "\n";
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
