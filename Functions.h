//
// Created by William Haugland on 23/10/2025.
//

#ifndef AIS4104_ASSIGNMENT_3_FUNCTIONS_H
#define AIS4104_ASSIGNMENT_3_FUNCTIONS_H

#include <eigen3/Eigen/Dense>
#include <string>
#include <vector>
#include <cmath>
#include <iostream>
#include <functional>
#include <numbers>

constexpr double PI = 3.14159265358979323846;
constexpr double deg_to_rad = std::numbers::pi / 180.0;
constexpr double rad_to_deg = 180.0 / std::numbers::pi;


// Utility functions


Eigen::Matrix3d skew_symmetric(const Eigen::Vector3d& vec);
Eigen::Matrix3d rotate_x(double degrees);
Eigen::Matrix3d rotate_y(double degrees);
Eigen::Matrix3d rotate_z(double degrees);
Eigen::Matrix3d rotate_x_rad(double rad);
Eigen::Matrix3d rotate_y_rad(double rad);
Eigen::Matrix3d rotate_z_rad(double rad);
Eigen::Matrix3d rotation_matrix_from_axis_angle(const Eigen::Vector3d &axis, double degrees);
Eigen::Matrix3d rotation_matrix_from_euler_zyx(const Eigen::Vector3d &e);
Eigen::Matrix4d transformation_matrix(const Eigen::Matrix3d &R, const Eigen::Vector3d &p);

// Assignment 2 helpers
Eigen::Vector3d euler_zyx_from_rotation_matrix(const Eigen::Matrix3d &r);
Eigen::VectorXd twist(const Eigen::Vector3d &w, const Eigen::Vector3d &v);
Eigen::VectorXd screw_axis(const Eigen::Vector3d &q, const Eigen::Vector3d &s, double h);
Eigen::MatrixXd adjoint_matrix(const Eigen::Matrix4d &tf);
double cot(double x);

// Exponential / Logarithm maps
Eigen::Matrix3d matrix_exponential(const Eigen::Vector3d &w, double theta);
std::pair<Eigen::Vector3d, double> matrix_logarithm(const Eigen::Matrix3d &r);
Eigen::Matrix4d matrix_exponential(const Eigen::Vector3d &w, const Eigen::Vector3d &v, double theta);
std::pair<Eigen::VectorXd, double> matrix_logarithm(const Eigen::Matrix4d &t);

// Forward kinematics
Eigen::Matrix4d planar_3r_fk_transform(const std::vector<double> &joint_positions);
Eigen::Matrix4d planar_3r_fk_screw(const std::vector<double> &joint_positions);
Eigen::Matrix4d ur3e_fk_screw(const std::vector<double> &joint_positions);
Eigen::Matrix4d ur3e_fk_transform(const std::vector<double> &joint_positions);

void print_pose(const std::string &label, const Eigen::Matrix4d &tf);

// UR3e kinematic chain and FK
std::pair<Eigen::Matrix4d, std::vector<Eigen::VectorXd>> ur3e_space_chain();
std::pair<Eigen::Matrix4d, std::vector<Eigen::VectorXd>> ur3e_body_chain();
Eigen::Matrix4d ur3e_space_fk(const Eigen::VectorXd &joint_positions);
Eigen::Matrix4d ur3e_body_fk(const Eigen::VectorXd &joint_positions);
void ur3e_test_fk();

class Functions {
};



#endif //AIS4104_ASSIGNMENT_3_FUNCTIONS_H