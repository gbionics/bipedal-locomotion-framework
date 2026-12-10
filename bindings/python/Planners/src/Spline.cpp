/**
 * @file Spline.cpp
 * @authors Giulio Romualdi, Diego Ferigo
 * @copyright 2020 Istituto Italiano di Tecnologia (IIT). This software may be modified and
 * distributed under the terms of the BSD-3-Clause license.
 */

#include <Eigen/Dense>

#include <chrono>
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <BipedalLocomotion/Math/CubicSpline.h>
#include <BipedalLocomotion/Math/QuinticSpline.h>
#include <BipedalLocomotion/Math/Spline.h>

#include <BipedalLocomotion/bindings/Planners/Spline.h>
#include <BipedalLocomotion/bindings/System/Advanceable.h>

namespace BipedalLocomotion
{
namespace bindings
{
namespace Planners
{

struct PySplineState : public BipedalLocomotion::Math::TrajectoryPoint<Eigen::VectorXd>
{
    using BipedalLocomotion::Math::TrajectoryPoint<Eigen::VectorXd>::TrajectoryPoint;
};

// The deprecated BipedalLocomotion::Planners spline aliases refer to these Math types.
using Spline = BipedalLocomotion::Math::Spline<Eigen::VectorXd>;
using CubicSpline = BipedalLocomotion::Math::CubicSpline<Eigen::VectorXd>;
using QuinticSpline = BipedalLocomotion::Math::QuinticSpline<Eigen::VectorXd>;

struct PySpline : public Spline
{
    using Spline::Spline;
};

struct PyCubicSpline : public CubicSpline
{
    using CubicSpline::CubicSpline;
};

struct PyQuinticSpline : public QuinticSpline
{
    using QuinticSpline::QuinticSpline;
};

void CreateSpline(pybind11::module& module)
{
    namespace py = ::pybind11;
    using namespace BipedalLocomotion::Math;

    py::class_<PySplineState, TrajectoryPoint<Eigen::VectorXd>>(module, "SplineState")
        .def(py::init([]() {
            PyErr_WarnEx(PyExc_DeprecationWarning,
                         "bipedal_locomotion.planners.SplineState is deprecated please use "
                         "bipedal_locomotion.math.TrajectoryPoint instead.",
                         1);
            return PySplineState();
        }));

    py::class_<PySpline, //
               Spline>(module, "Spline");
}

void CreateCubicSpline(pybind11::module& module)
{
    namespace py = ::pybind11;

    // The deprecated Python API intentionally exposes these deprecated C++ methods.
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4996)
#elif defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
    const auto setFinalConditions
        = py::overload_cast<Eigen::Ref<const Eigen::VectorXd>>(&CubicSpline::setFinalConditions);
    const auto setInitialConditions
        = py::overload_cast<Eigen::Ref<const Eigen::VectorXd>>(&CubicSpline::setInitialConditions);
#if defined(_MSC_VER)
#pragma warning(pop)
#elif defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

    py::class_<PyCubicSpline, //
               CubicSpline>(module, "CubicSpline")
        .def(py::init([]() {
            PyErr_WarnEx(PyExc_DeprecationWarning,
                         "bipedal_locomotion.planners.CubicSpline is deprecated, use "
                         "bipedal_locomotion.math.CubicSpline instead.",
                         1);
            return std::make_unique<PyCubicSpline>();
        }))
        .def("set_final_conditions", setFinalConditions, py::arg("velocity"))
        .def("set_initial_conditions", setInitialConditions, py::arg("velocity"));
}

void CreateQuinticSpline(pybind11::module& module)
{
    namespace py = ::pybind11;
    py::class_<PyQuinticSpline, //
               QuinticSpline>(module, "QuinticSpline")
        .def(py::init([]() {
            PyErr_WarnEx(PyExc_DeprecationWarning,
                         "bipedal_locomotion.planners.QuinticSpline is deprecated, use "
                         "bipedal_locomotion.math.QuinticSpline instead.",
                         1);
            return std::make_unique<PyQuinticSpline>();
        }));
}

} // namespace Planners
} // namespace bindings
} // namespace BipedalLocomotion
