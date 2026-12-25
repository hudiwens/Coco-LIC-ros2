// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 hudiwens
//
// Runs Coco-LIC on a ROS 2 bag, like its odometry_node.cpp does on a ROS 1 bag.
//
// parameters:
//   config_path   main configuration file, .../config/ct_odometry_*.yaml; the files that it names are searched next to it
//   bag_path      directory of the ROS 2 bag (default: bag_path in the configuration)
//   start         start in the bag in seconds (default: bag_start in the configuration)
//   duration      duration in seconds, negative: up to the end (default: bag_durr in the configuration)
//   output_path   existing directory for the trajectory (default: the current one)
//   recording     new ROS 2 bag for the inputs of Gaussian-LIC (default: none)

#include "ros1_compat.h"

#include <cstdlib>
#include <filesystem>
#include <iostream>

#include <glog/logging.h>
#include <yaml-cpp/yaml.h>

#include <odom/odometry_manager.h>

namespace fs = std::filesystem;

namespace
{

void run(ros::NodeHandle& handle)
{
    const auto& node = ros1_compat::Context::instance().node;
    std::string config_path, bag_path, output_path;
    if (!handle.getParam("config_path", config_path)) throw std::runtime_error("the parameter config_path is missing");
    YAML::Node config = YAML::LoadFile(config_path);

    // Coco-LIC looks for the other files in <project_path>/config.
    const fs::path directory = fs::canonical(config_path).parent_path();
    if (directory.filename() != "config") throw std::runtime_error("the configuration has to be in a directory called config");
    node->declare_parameter("project_path", directory.parent_path().string());

    if (!handle.getParam("bag_path", bag_path)) bag_path = config["bag_path"].as<std::string>();
    if (!fs::exists(bag_path)) throw std::runtime_error("there is no bag " + bag_path);
    bag_path = fs::canonical(bag_path).string();
    config["bag_path"] = bag_path;
    if (node->has_parameter("bag_path")) node->set_parameter(rclcpp::Parameter("bag_path", bag_path));
    double seconds = 0;
    if (handle.getParam("start", seconds)) config["bag_start"] = seconds;
    if (handle.getParam("duration", seconds)) config["bag_durr"] = seconds;
    if (handle.getParam("output_path", output_path)) fs::current_path(output_path);

    // Never deleted: one of its threads does not end.
    auto* odometry = new cocolic::OdometryManager(config, handle);
    if (!ros::ok()) throw std::runtime_error("the bag has none of the topics of the configuration");
    odometry->RunBag();
    odometry->SaveOdometry();
    // Coco-LIC names the trajectory after files that end in .bag only.
    for (const std::string mode : {"LICO", "LIO"})
        if (fs::exists("_" + mode + ".txt")) fs::rename("_" + mode + ".txt", fs::path(bag_path).stem().string() + "_" + mode + ".txt");
}

}  // namespace

int main(int argc, char** argv)
{
    google::InitGoogleLogging(argv[0]);
    ros::init(argc, argv, "coco_lic");
    int status = 0;
    try
    {
        ros::NodeHandle handle("~");
        run(handle);
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(ros1_compat::logger(), "%s", error.what());
        status = 1;
    }
    ros1_compat::Context::instance().finishRecording();
    google::FlushLogFiles(google::INFO);
    std::cout.flush();
    std::_Exit(status);  // without waiting for that thread
}
