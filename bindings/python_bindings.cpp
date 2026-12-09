#include <nanobind/nanobind.h>
#include <nanobind/stl/function.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/vector.h>

#include <detplan/dprm_star.hpp>
#include <detplan/real_vector_space.hpp>
#include <detplan/reeds_shepp_space.hpp>
#include <detplan/rrt_connect.hpp>
#include <detplan/se2_space.hpp>
#include <detplan/shortcut.hpp>
#include <detplan/trace.hpp>
#include <detplan/trajectory.hpp>
#include <detplan/version.hpp>
#include <detplan/world.hpp>

namespace nb = nanobind;
using namespace detplan;

namespace {
// A callable from CallTrace::wrap_* records into the trace, so it must keep the
// trace's Python object alive. nb::keep_alive can't: functions aren't weak-referenceable.
template <typename Fn>
Fn holding_trace(CallTrace& trace, Fn fn) {
  return [keep = nb::find(&trace), fn = std::move(fn)](const auto&... args) {
    return fn(args...);
  };
}
}  // namespace

NB_MODULE(detplan, m) {
  m.doc()               = "Deterministic sampling-based motion planning";
  m.attr("__version__") = DETPLAN_VERSION;

  nb::class_<State>(m, "State")
      .def(nb::init<>())
      .def("__init__",
           [](State* s, std::vector<double> v) { new (s) State{std::move(v)}; })
      .def_rw("values", &State::values)
      .def("dim", &State::dim);

  nb::class_<Bounds>(m, "Bounds")
      .def(nb::init<>())
      .def("__init__",
           [](Bounds* b, std::vector<double> low, std::vector<double> high) {
             new (b) Bounds{std::move(low), std::move(high)};
           })
      .def_rw("low", &Bounds::low)
      .def_rw("high", &Bounds::high);

  nb::enum_<Status>(m, "Status")
      .value("SOLVED", Status::kSolved)
      .value("APPROXIMATE", Status::kApproximate)
      .value("TIMEOUT", Status::kTimeout)
      .value("INVALID", Status::kInvalid);

  nb::class_<PlannerParams>(m, "PlannerParams")
      .def(nb::init<>())
      .def_rw("seed", &PlannerParams::seed)
      .def_rw("env_hash", &PlannerParams::env_hash)
      .def_rw("position_quantum", &PlannerParams::position_quantum)
      .def_rw("angle_quantum", &PlannerParams::angle_quantum)
      .def_rw("max_samples", &PlannerParams::max_samples)
      .def_rw("goal_bias", &PlannerParams::goal_bias)
      .def_rw("step_size", &PlannerParams::step_size)
      .def_rw("connection_gamma", &PlannerParams::connection_gamma);

  nb::class_<PlannerStats>(m, "PlannerStats")
      .def_ro("samples_drawn", &PlannerStats::samples_drawn)
      .def_ro("nn_queries", &PlannerStats::nn_queries)
      .def_ro("collision_checks", &PlannerStats::collision_checks)
      .def_ro("nodes_in_tree", &PlannerStats::nodes_in_tree)
      .def_ro("solve_time_ms", &PlannerStats::solve_time_ms);

  nb::class_<PlanResult>(m, "PlanResult")
      .def_ro("status", &PlanResult::status)
      .def_ro("path", &PlanResult::path)
      .def_ro("cost", &PlanResult::cost)
      .def_ro("input_digest", &PlanResult::input_digest)
      .def_ro("solution_digest", &PlanResult::solution_digest)
      .def_ro("stats", &PlanResult::stats);

  nb::class_<StateSpace>(m, "StateSpace")
      .def("distance", &StateSpace::distance, nb::arg("a"), nb::arg("b"))
      .def("interpolate", &StateSpace::interpolate, nb::arg("a"), nb::arg("b"),
           nb::arg("t"))
      .def("motion_polyline", &StateSpace::motion_polyline, nb::arg("a"), nb::arg("b"));
  nb::class_<RealVectorSpace, StateSpace>(m, "RealVectorSpace").def(nb::init<Bounds>());
  nb::class_<SE2Space, StateSpace>(m, "SE2Space")
      .def(nb::init<Bounds, double>(), nb::arg("bounds"),
           nb::arg("angular_weight") = 1.0);
  nb::class_<ReedsSheppSpace, StateSpace>(m, "ReedsSheppSpace")
      .def(nb::init<Bounds, double, double>(), nb::arg("bounds"),
           nb::arg("turning_radius"), nb::arg("chord_tolerance") = 1e-3);

  nb::class_<World>(m, "World")
      .def(nb::init<std::size_t>(), nb::arg("dim"))
      .def("add_box", &World::add_box, nb::arg("low"), nb::arg("high"))
      .def("add_sphere", &World::add_sphere, nb::arg("center"), nb::arg("radius"))
      .def("dim", &World::dim)
      .def("is_valid", &World::is_valid, nb::arg("s"))
      .def("is_motion_valid",
           nb::overload_cast<const State&, const State&>(&World::is_motion_valid,
                                                         nb::const_),
           nb::arg("a"), nb::arg("b"))
      .def("is_motion_valid",
           nb::overload_cast<const StateSpace&, const State&, const State&>(
               &World::is_motion_valid, nb::const_),
           nb::arg("space"), nb::arg("a"), nb::arg("b"))
      .def("hash", &World::hash);

  const auto bind_planner = [&m](auto tag, const char* name) {
    using P = decltype(tag);
    nb::class_<P>(m, name)
        .def(nb::init<>())
        .def(
            "solve",
            [](P& self, const State& start, const State& goal, const StateSpace& space,
               const ValidityFn& is_valid, const MotionValidityFn& is_motion_valid,
               const PlannerParams& params) {
              return self.solve(start, goal, space, is_valid, is_motion_valid, params);
            },
            nb::arg("start"), nb::arg("goal"), nb::arg("space"), nb::arg("is_valid"),
            nb::arg("is_motion_valid"), nb::arg("params"))
        .def(
            "solve",
            [](P& self, const State& start, const State& goal, const StateSpace& space,
               const World& world, const PlannerParams& params) {
              return detplan::solve(self, start, goal, space, world, params);
            },
            nb::arg("start"), nb::arg("goal"), nb::arg("space"), nb::arg("world"),
            nb::arg("params"));
  };
  bind_planner(RRTConnect{}, "RRTConnect");
  bind_planner(DPRMStar{}, "DPRMStar");

  m.def("shortcut",
        nb::overload_cast<const PlanResult&, const StateSpace&, const MotionValidityFn&,
                          const PlannerParams&>(&shortcut),
        nb::arg("result"), nb::arg("space"), nb::arg("is_motion_valid"),
        nb::arg("params"));
  m.def("shortcut",
        nb::overload_cast<const PlanResult&, const StateSpace&, const World&,
                          const PlannerParams&>(&shortcut),
        nb::arg("result"), nb::arg("space"), nb::arg("world"), nb::arg("params"));

  nb::class_<TraceEntry>(m, "TraceEntry")
      .def_ro("input", &TraceEntry::input)
      .def_ro("result", &TraceEntry::result);
  nb::class_<CallTrace>(m, "CallTrace")
      .def(nb::init<>())
      .def(
          "wrap_valid",
          [](CallTrace& self, ValidityFn f) {
            return holding_trace(self, self.wrap_valid(std::move(f)));
          },
          nb::arg("f"))
      .def(
          "wrap_motion",
          [](CallTrace& self, MotionValidityFn f) {
            return holding_trace(self, self.wrap_motion(std::move(f)));
          },
          nb::arg("f"))
      .def("entries", &CallTrace::entries);
  m.def("first_divergence", &first_divergence, nb::arg("a"), nb::arg("b"));

  nb::class_<Trajectory>(m, "Trajectory")
      .def(nb::init<std::vector<State>, std::vector<double>, std::vector<double>>(),
           nb::arg("path"), nb::arg("max_velocity"), nb::arg("max_acceleration"))
      .def("duration", &Trajectory::duration)
      .def("waypoint_times", &Trajectory::waypoint_times)
      .def("position", &Trajectory::position, nb::arg("t"))
      .def("velocity", &Trajectory::velocity, nb::arg("t"));
}
