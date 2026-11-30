#pragma once

#include <cmath>
#include <limits>
#include <unity.h>
#include "Filters/ExtendedKalmanFilter.h"
#include <ArduinoEigen/Eigen/Geometry>

namespace test_extended_kalman_filter {

using Filter = astra::ExtendedKalmanFilter;

Eigen::MatrixXd sentinel()
{
    Eigen::MatrixXd value(2, 2);
    value << 11, 12, 21, 22;
    return value;
}

void assertPreserved(const Eigen::MatrixXd &value)
{
    TEST_ASSERT_EQUAL(2, value.rows());
    TEST_ASSERT_EQUAL(2, value.cols());
    TEST_ASSERT_EQUAL_DOUBLE(11, value(0, 0));
    TEST_ASSERT_EQUAL_DOUBLE(12, value(0, 1));
    TEST_ASSERT_EQUAL_DOUBLE(21, value(1, 0));
    TEST_ASSERT_EQUAL_DOUBLE(22, value(1, 1));
}

void test_sensor_jacobians_predict_physical_measurement_changes()
{
    const Eigen::Vector3d position(125, -32, 240);
    Eigen::Matrix<double, 10, 1> error;
    error << 0.35, -0.7, 1.2, -2.3, 3.4, -4.5, 0.01, -0.02, 0.03, 0.04;
    const Eigen::Vector3d perturbedPosition = position + error.head<3>();

    // Baro reports altitude relative to the launch origin, not pressure or NED Down.
    const double padAltitude = 123.5;
    const double altitudeBefore = (padAltitude + position.z()) - padAltitude;
    const double altitudeAfter = (padAltitude + perturbedPosition.z()) - padAltitude;
    const Eigen::Matrix<double, 1, 1> baroChange = Filter::BarometerJacobian() * error;
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, altitudeAfter - altitudeBefore, baroChange(0));

    // GPS has already been converted into local East/North metres by State.
    const Eigen::Vector2d gpsBefore(position.x(), position.y());
    const Eigen::Vector2d gpsAfter(perturbedPosition.x(), perturbedPosition.y());
    const Eigen::Vector2d gpsChange = Filter::GPSHorizontalJacobian() * error;
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, gpsAfter.x() - gpsBefore.x(), gpsChange.x());
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, gpsAfter.y() - gpsBefore.y(), gpsChange.y());
}

Eigen::VectorXd navigationPoint()
{
    Eigen::VectorXd point(11);
    point << 125, -32, 240, 0.3, -0.7, 1.5, 0.3, -0.4, 0.5, 0.7, 1.2;
    point.segment<4>(6).normalize();
    return point;
}

Eigen::MatrixXd bodyVectorMeasurementJacobian(const Eigen::VectorXd &point,
                                             const Eigen::Vector3d &field)
{
    Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(3, 11);
    const double w = point(6);
    const Eigen::Vector3d qv = point.segment<3>(7);
    // R(q)^T field = field - 2*w*(qv x field) + 2*qv x (qv x field).
    jacobian.col(6) = -2 * qv.cross(field);
    for (int j = 0; j < 3; ++j) {
        const Eigen::Vector3d axis = Eigen::Vector3d::Unit(j);
        jacobian.col(7 + j) = -2 * w * axis.cross(field)
            + 2 * axis.cross(qv.cross(field)) + 2 * qv.cross(axis.cross(field));
    }
    return jacobian;
}

Eigen::VectorXd injectNavigationError(const Eigen::VectorXd &point,
                                     const Eigen::Matrix<double, 10, 1> &error)
{
    Eigen::VectorXd perturbed = point;
    perturbed.head<6>() += error.head<6>();
    perturbed(10) += error(9);
    const Eigen::Quaterniond q(point(6), point(7), point(8), point(9));
    const Eigen::Vector3d angle = error.segment<3>(6);
    const Eigen::Quaterniond delta = angle.norm() == 0 ? Eigen::Quaterniond::Identity()
        : Eigen::Quaterniond(Eigen::AngleAxisd(angle.norm(), angle.normalized()));
    const Eigen::Quaterniond rotated = q * delta;
    perturbed.segment<4>(6) << rotated.w(), rotated.x(), rotated.y(), rotated.z();
    return perturbed;
}

void test_navigation_measurement_jacobian_matches_right_local_rotation()
{
    const Eigen::VectorXd point = navigationPoint();
    Eigen::Vector3d field(0.23, -0.11, 0.41);
    const Eigen::MatrixXd nominalJacobian = bodyVectorMeasurementJacobian(point, field);
    Eigen::MatrixXd jacobian;
    TEST_ASSERT_EQUAL(NUMX_OK,
        Filter::ConvertNavigationMeasurementJacobian(nominalJacobian, point, jacobian));
    TEST_ASSERT_EQUAL(3, jacobian.rows());
    TEST_ASSERT_EQUAL(10, jacobian.cols());
    const double step = 1e-5;
    for (int j = 0; j < 10; ++j) {
        Eigen::Matrix<double, 10, 1> error = Eigen::Matrix<double, 10, 1>::Zero();
        error(j) = step;
        const Eigen::VectorXd plus = injectNavigationError(point, error);
        error(j) = -step;
        const Eigen::VectorXd minus = injectNavigationError(point, error);
        const Eigen::Quaterniond qPlus(plus(6), plus(7), plus(8), plus(9));
        const Eigen::Quaterniond qMinus(minus(6), minus(7), minus(8), minus(9));
        const Eigen::Vector3d expected =
            (qPlus.conjugate() * field - qMinus.conjugate() * field) / (2 * step);
        for (int i = 0; i < 3; ++i) {
            TEST_ASSERT_DOUBLE_WITHIN(2e-6, expected(i), jacobian(i, j));
        }
    }
}

void test_navigation_measurement_jacobian_maps_translation_and_drag_coordinates()
{
    const Eigen::VectorXd point = navigationPoint();
    Eigen::MatrixXd nominalJacobian = Eigen::MatrixXd::Zero(2, 11);
    nominalJacobian.block<1, 6>(0, 0) << 1, 2, 3, 4, 5, 6;
    nominalJacobian(0, 10) = 7;
    nominalJacobian(1, 2) = 2 * point(2);
    nominalJacobian(1, 3) = point(10);
    nominalJacobian(1, 10) = point(3);
    Eigen::MatrixXd jacobian;
    TEST_ASSERT_EQUAL(NUMX_OK,
        Filter::ConvertNavigationMeasurementJacobian(nominalJacobian, point, jacobian));
    Eigen::Matrix<double, 2, 10> expected = Eigen::Matrix<double, 2, 10>::Zero();
    expected.block<1, 6>(0, 0) << 1, 2, 3, 4, 5, 6;
    expected(0, 9) = 7;
    expected(1, 2) = 2 * point(2);
    expected(1, 3) = point(10);
    expected(1, 9) = point(3);
    for (int i = 0; i < 2; ++i) {
        for (int j = 0; j < 10; ++j) {
            TEST_ASSERT_DOUBLE_WITHIN(1e-5, expected(i, j), jacobian(i, j));
        }
    }
}

void test_navigation_measurement_jacobian_preserves_result_on_failure()
{
    const Eigen::VectorXd point = navigationPoint();
    const Eigen::MatrixXd nominalJacobian = Eigen::MatrixXd::Zero(1, 11);
    Eigen::MatrixXd jacobian = sentinel();
    TEST_ASSERT_EQUAL(NUMX_ERR_INVALID_ARG, Filter::ConvertNavigationMeasurementJacobian(
        nominalJacobian, point.head(10), jacobian));
    assertPreserved(jacobian);
    Eigen::VectorXd invalid = point;
    invalid.segment<4>(6) *= 2;
    TEST_ASSERT_EQUAL(NUMX_ERR_INVALID_ARG,
        Filter::ConvertNavigationMeasurementJacobian(nominalJacobian, invalid, jacobian));
    assertPreserved(jacobian);
    invalid = point;
    invalid(6) = std::numeric_limits<double>::quiet_NaN();
    TEST_ASSERT_EQUAL(NUMX_ERR_INVALID_ARG,
        Filter::ConvertNavigationMeasurementJacobian(nominalJacobian, invalid, jacobian));
    assertPreserved(jacobian);
    TEST_ASSERT_EQUAL(NUMX_ERR_INVALID_ARG, Filter::ConvertNavigationMeasurementJacobian(
        Eigen::MatrixXd::Zero(1, 10), point, jacobian));
    assertPreserved(jacobian);
}

void run_test_extended_kalman_filter_tests()
{
    RUN_TEST(test_sensor_jacobians_predict_physical_measurement_changes);
    RUN_TEST(test_navigation_measurement_jacobian_matches_right_local_rotation);
    RUN_TEST(test_navigation_measurement_jacobian_maps_translation_and_drag_coordinates);
    RUN_TEST(test_navigation_measurement_jacobian_preserves_result_on_failure);
}

} // namespace test_extended_kalman_filter
