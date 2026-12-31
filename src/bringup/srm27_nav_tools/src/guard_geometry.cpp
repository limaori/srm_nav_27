// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
// Geometry kernels for predictive_guard. No ROS state, worker threads or
// persistent buffers.
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace py = pybind11;

namespace
{
using Array = py::array_t<double>;
using Index = py::ssize_t;
constexpr double inf = std::numeric_limits<double>::infinity();

void check(bool valid)
{
  if (!valid) {
    throw std::invalid_argument("invalid guard array dimensions or sampling interval");
  }
}

// Under a fixed command, the velocity error stays parallel to the
// acceleration. The drive changes limits when the power crosses zero.
struct Ramp
{
  double braking;
  double driving;
  double fraction;

  double gain(double t) const
  {
    const double split = braking * fraction;
    return std::min(t, split) / braking +
           std::min(1. - fraction, std::max(0., t - split) / driving);
  }

  double integral(double t) const
  {
    const double split = braking * fraction;
    const double elapsed = std::max(0., t - split);
    const double first = std::min(t, split);
    const double second = std::min(elapsed, driving * (1. - fraction));
    return (t - .5 * first) * first / braking + (elapsed - .5 * second) * second / driving;
  }
};

// Same piecewise-linear velocity integral as travel(). Both cases include
// the command already queued in the drive before the actuation delay.
py::tuple travel(
  const Array & commands, const Array & measured, const Array & queued, double delay, double brake,
  double accel, Index cut, const Array & samples, bool split_power)
{
  const auto target = commands.unchecked<2>();
  const auto velocity = measured.unchecked<1>();
  const auto previous = queued.unchecked<1>();
  const auto time = samples.unchecked<1>();
  const Index n = time.shape(0), count = target.shape(0);
  check(
    count > 0 && target.shape(1) == 2 && velocity.shape(0) == 2 && previous.shape(0) == 2 &&
    cut >= 0 && cut < n && delay >= 0. && brake > 0. && accel > 0. && time(cut) >= delay);
  Array paths({count, n, Index(2)}), stopped({count, n, Index(2)}), ends(count);
  auto path = paths.mutable_unchecked<3>();
  auto stop = stopped.mutable_unchecked<3>();
  auto end = ends.mutable_unchecked<1>();
  const auto transition = [=](double dx, double dy, double vx, double vy) {
    const double dot = dx * vx + dy * vy;
    const double d2 = dx * dx + dy * dy;
    const double length = std::sqrt(d2);
    const double fraction =
      split_power ? std::clamp(-dot / std::max(1.e-15, d2), 0., 1.) : (dot < 0. ? 1. : 0.);
    return Ramp{std::max(.04, length / brake), std::max(.04, length / accel), fraction};
  };
  const double qx = previous(0) - velocity(0), qy = previous(1) - velocity(1);
  const auto queued_ramp = transition(qx, qy, velocity(0), velocity(1));
  const double gain = queued_ramp.gain(delay);
  const double vx = velocity(0) + qx * gain, vy = velocity(1) + qy * gain;
  // Position if the chassis held its speed after the pending command.
  std::vector<std::array<double, 2>> prefix(n);
  for (Index k = 0; k < n; ++k) {
    const double t = std::min(time(k), delay);
    const double f = queued_ramp.integral(t);
    prefix[k] = {
      t * velocity(0) + f * qx + (time(k) - t) * vx, t * velocity(1) + f * qy + (time(k) - t) * vy};
  }
  for (Index i = 0; i < count; ++i) {
    const double dx = target(i, 0) - vx, dy = target(i, 1) - vy;
    const auto ramp = transition(dx, dy, vx, vy);
    const double f = ramp.gain(time(cut) - delay);
    const double sx = vx + dx * f, sy = vy + dy * f;
    const double period = std::max(.001, std::sqrt(sx * sx + sy * sy) / brake);
    end(i) = time(cut) + period;
    for (Index k = 0; k < n; ++k) {
      const double a = ramp.integral(std::max(0., time(k) - delay));
      path(i, k, 0) = prefix[k][0] + a * dx;
      path(i, k, 1) = prefix[k][1] + a * dy;
      if (k <= cut) {
        stop(i, k, 0) = path(i, k, 0);
        stop(i, k, 1) = path(i, k, 1);
      } else {
        const double b = std::min(period, time(k) - time(cut));
        const double s = b - .5 * b * b / period;
        stop(i, k, 0) = path(i, cut, 0) + sx * s;
        stop(i, k, 1) = path(i, cut, 1) + sy * s;
      }
    }
  }
  return py::make_tuple(paths, stopped, ends);
}

// Shared by the normal sweep and the missed-replan comparison. Only the
// nominal command needs the entry root, so do not solve it for every sample.
template <class Path, class Forecast, class Measured>
double segmentGap(
  const Path & route, const Forecast & pos, const Measured & last, Index i, Index k, Index j,
  bool fixed, double r, double dt = 0., double * contact = nullptr)
{
  const double x = route(i, k, 0) - (fixed ? last(j, 0) : pos(k, j, 0));
  const double y = route(i, k, 1) - (fixed ? last(j, 1) : pos(k, j, 1));
  const double dx = route(i, k + 1, 0) - (fixed ? last(j, 0) : pos(k + 1, j, 0)) - x;
  const double dy = route(i, k + 1, 1) - (fixed ? last(j, 1) : pos(k + 1, j, 1)) - y;
  const double a = dx * dx + dy * dy, b = x * dx + y * dy, c = x * x + y * y;
  const double den = std::max(a, 1.e-15);
  const double u = std::clamp(-b / den, 0., 1.);
  const double gap = std::sqrt(std::max(0., c + u * (2. * b + a * u))) - r;
  if (contact && gap <= 0.) {
    const double d = c - r * r;
    const double root = d <= 0. ? 0. : (-b - std::sqrt(std::max(0., b * b - a * d))) / den;
    *contact = std::min(*contact, (k + std::clamp(root, 0., 1.)) * dt);
  }
  return gap;
}

// The stationary part of a braking trajectory still matters if a moving
// obstacle is approaching it. Compare to the stop command per obstacle and
// per time interval, including blind tracks. Called only if all choices fail.
py::array_t<bool> saferStops(
  const Array & braking, const Array & future, const Array & radii, const Array & centres,
  const Array & blind, Index baseline, double margin)
{
  const auto stop = braking.unchecked<3>();
  const auto pos = future.unchecked<3>();
  const auto radius = radii.unchecked<2>();
  const auto last = centres.unchecked<2>();
  const auto extra = blind.unchecked<1>();
  const Index count = stop.shape(0), n = stop.shape(1), m = pos.shape(1);
  check(
    baseline >= 0 && baseline < count && margin >= 0. && n >= 2 && m > 0 && stop.shape(2) == 2 &&
    pos.shape(0) == n && pos.shape(2) == 2 && radius.shape(0) == n && radius.shape(1) == m &&
    last.shape(0) == m && last.shape(1) == 2 && extra.shape(0) == m);
  py::array_t<bool> result(count);
  auto accepted = result.mutable_unchecked<1>();
  const auto gap = [&](Index i, Index k, Index j) {
    const double r = std::max(radius(k, j), radius(k + 1, j));
    const double clearance = segmentGap(stop, pos, last, i, k, j, false, r);
    return extra(j) > 0. ? std::min(clearance, segmentGap(stop, pos, last, i, k, j, true, extra(j)))
                         : clearance;
  };
  double worst = 0.;
  Array limits({n - 1, m});
  auto floor = limits.mutable_unchecked<2>();
  for (Index k = 0; k < n - 1; ++k) {
    for (Index j = 0; j < m; ++j) {
      floor(k, j) = std::min(0., gap(baseline, k, j));
      worst = std::min(worst, floor(k, j));
    }
  }
  for (Index i = 0; i < count; ++i) {
    bool ok = worst < -margin && i != baseline;
    for (Index k = 0; ok && k < n - 1; ++k) {
      for (Index j = 0; j < m; ++j) {
        const double d = gap(i, k, j);
        if (!(d >= floor(k, j) - 1.e-6 && d > worst + margin)) {
          ok = false;
          break;
        }
      }
    }
    accepted(i) = ok;
  }
  return result;
}

// Consume the predicted and measured centres in one pass. Keep per-segment
// minima for emergency scoring, and individual TTCs only for the nominal path.
py::tuple sweep(
  const Array & paths, const Array & bend, const Array & braking, const Array & times,
  const Array & future, const Array & radii, const Array & centres, const Array & blind,
  double observed_radius, Index steps, double dt)
{
  const auto path = paths.unchecked<3>();
  const auto curve = bend.unchecked<3>();
  const auto stop = braking.unchecked<3>();
  const auto end = times.unchecked<1>();
  const auto pos = future.unchecked<3>();
  const auto radius = radii.unchecked<2>();
  const auto last = centres.unchecked<2>();
  const auto extra = blind.unchecked<1>();
  const Index count = path.shape(0), n = path.shape(1), m = pos.shape(1);
  check(
    count > 0 && m > 0 && steps >= 6 && steps < n && dt > 0. && path.shape(2) == 2 &&
    curve.shape(0) == count && curve.shape(1) <= n && curve.shape(2) == 2 &&
    stop.shape(0) == count && stop.shape(1) == n && stop.shape(2) == 2 && end.shape(0) == count &&
    pos.shape(0) == n && pos.shape(2) == 2 && radius.shape(0) == n && radius.shape(1) == m &&
    last.shape(0) == m && last.shape(1) == 2 && extra.shape(0) == m);
  Array gaps({count, n - 1}), measured(count), stopped(count), horizon(count), closest(m),
    contact(m);
  auto risk = gaps.mutable_unchecked<2>();
  auto near = measured.mutable_unchecked<1>();
  auto brake = stopped.mutable_unchecked<1>();
  auto exposed = horizon.mutable_unchecked<1>();
  auto minimum = closest.mutable_unchecked<1>();
  auto ttc = contact.mutable_unchecked<1>();
  for (Index j = 0; j < m; ++j) {
    minimum(j) = ttc(j) = inf;
  }
  for (Index i = 0; i < count; ++i) {
    near(i) = brake(i) = exposed(i) = inf;
    for (Index k = 0; k < n - 1; ++k) {
      double worst = inf;
      for (Index j = 0; j < m; ++j) {
        const auto segment = [&](const auto & route, bool fixed, double r, bool nominal) {
          const bool requested = nominal && i == 0;
          const double gap =
            segmentGap(route, pos, last, i, k, j, fixed, r, dt, requested ? &ttc(j) : nullptr);
          if (requested) {
            minimum(j) = std::min(minimum(j), gap);
          }
          return gap;
        };
        const double r = std::max(radius(k, j), radius(k + 1, j));
        worst = std::min(worst, segment(path, false, r, true));
        if (k + 1 < curve.shape(1)) {
          worst = std::min(worst, segment(curve, false, r, true));
        }
        if (k < 6 || (k < steps && extra(j) > 0.)) {
          near(i) =
            std::min(near(i), segment(path, true, std::max(observed_radius, extra(j)), false));
        }
        // The stationary tail is only used to rank emergency choices.
        // Capture it here instead of sweeping all three paths again.
        if (k < steps || k * dt < end(i)) {
          double clearance = segment(stop, false, r, false);
          if (extra(j) > 0.) {
            clearance = std::min(clearance, segment(stop, true, extra(j), false));
          }
          if (k * dt < end(i)) {
            brake(i) = std::min(brake(i), clearance);
          }
          exposed(i) = std::min(exposed(i), clearance);
        }
      }
      risk(i, k) = worst;
    }
  }
  return py::make_tuple(gaps, measured, stopped, horizon, closest, contact);
}

// Dilation by a 3x3 square followed by four-connected labelling. Two
// occupied bins join when their squares overlap or share a grid edge.
// A corner-to-corner contact at (3,3) is not an edge. Visit occupied
// bins in row-major order to keep the same ordering as ndimage.label.
py::array_t<int> components(const py::array_t<Index> & cells)
{
  const auto xy = cells.unchecked<2>();
  constexpr int width = 145;
  constexpr int count = width * width;
  check(xy.shape(1) == 2);
  std::array<int, count> labels{};
  std::vector<int> bins;
  bins.reserve(std::min<Index>(count, xy.shape(0)));
  for (Index i = 0; i < xy.shape(0); ++i) {
    check(xy(i, 0) >= 3 && xy(i, 0) < width - 3 && xy(i, 1) >= 3 && xy(i, 1) < width - 3);
    const int bin = static_cast<int>(xy(i, 0) * width + xy(i, 1));
    if (labels[bin] == 0) {
      bins.push_back(bin);
      labels[bin] = -1;
    }
  }
  std::sort(bins.begin(), bins.end());
  int id = 0;
  std::vector<int> stack;
  for (const int seed : bins) {
    if (labels[seed] >= 0) {
      continue;
    }
    labels[seed] = ++id;
    stack.push_back(seed);
    while (!stack.empty()) {
      const int bin = stack.back();
      stack.pop_back();
      for (int dx = -3; dx <= 3; ++dx) {
        const int span = std::abs(dx) == 3 ? 2 : 3;
        for (int dy = -span; dy <= span; ++dy) {
          const int next = bin + dx * width + dy;
          if (labels[next] < 0) {
            labels[next] = id;
            stack.push_back(next);
          }
        }
      }
    }
  }
  py::array_t<int> result(xy.shape(0));
  auto out = result.mutable_unchecked<1>();
  for (Index i = 0; i < xy.shape(0); ++i) {
    out(i) = labels[xy(i, 0) * width + xy(i, 1)];
  }
  return result;
}

// Fit the visible chassis arc with a radius prior. The two-parameter
// Gauss-Newton system has a positive diagonal regularizer on every scan.
Array centres(const Array & points, const py::array_t<int> & groups, const Array & position)
{
  const auto xy = points.unchecked<2>();
  const auto labels = groups.unchecked<1>();
  const auto eye = position.unchecked<1>();
  const Index count = xy.shape(0);
  check(xy.shape(1) == 2 && labels.shape(0) == count && eye.shape(0) == 2);
  struct Cluster
  {
    Index size = 0, head = -1, tail = -1;
    double x = 0., y = 0., left = inf, right = -inf, bottom = inf, top = -inf;
  };
  std::vector<Index> next(count, -1);
  std::vector<Cluster> bins;
  for (Index i = 0; i < count; ++i) {
    const Index id = labels(i);
    check(id > 0 && id <= std::min<Index>(count, 145 * 145));
    if (static_cast<Index>(bins.size()) <= id) bins.resize(id + 1);
    auto & bin = bins[id];
    if (bin.size++ == 0)
      bin.head = i;
    else
      next[bin.tail] = i;
    bin.tail = i;
    const double x = xy(i, 0), y = xy(i, 1);
    bin.x += x;
    bin.y += y;
    bin.left = std::min(x, bin.left);
    bin.right = std::max(x, bin.right);
    bin.top = std::max(y, bin.top);
    bin.bottom = std::min(y, bin.bottom);
  }
  std::vector<std::array<double, 2>> result;
  for (const auto & bin : bins) {
    if (bin.size < 4) continue;
    const double span = std::hypot(bin.right - bin.left, bin.top - bin.bottom);
    if (span <= .08 || span >= .93) continue;
    double x = bin.x / bin.size, y = bin.y / bin.size;
    const double dx = x - eye(0), dy = y - eye(1);
    const double shift = .22 / std::max(.01, std::hypot(dx, dy));
    x += shift * dx;
    y += shift * dy;
    for (int k = 0; k < 3; ++k) {
      double xx = .08 * bin.size, xy_sum = 0., yy = xx, bx = 0., by = 0.;
      for (Index i = bin.head; i >= 0; i = next[i]) {
        const double a = x - xy(i, 0), b = y - xy(i, 1);
        const double length = std::max(1.e-4, std::sqrt(a * a + b * b));
        const double u = a / length, v = b / length;
        xx += u * u;
        xy_sum += u * v;
        yy += v * v;
        bx += u * (.274 - length);
        by += v * (.274 - length);
      }
      const double det = xx * yy - xy_sum * xy_sum;
      x += (yy * bx - xy_sum * by) / det;
      y += (xx * by - xy_sum * bx) / det;
    }
    result.push_back({x, y});
  }
  Array out({static_cast<Index>(result.size()), Index(2)});
  auto rows = out.mutable_unchecked<2>();
  for (Index i = 0; i < rows.shape(0); ++i) {
    rows(i, 0) = result[i][0];
    rows(i, 1) = result[i][1];
  }
  return out;
}

// Soft preference for a fast target that can brake and return along its
// recent axis. The two ends of its reachable interval are shared by all
// candidate translations, including those with a curved MPC prediction.
Array turnRisk(
  const Array & paths, const Array & times, const Array & centre, const Array & axis, double cruise,
  double velocity, double confidence, double age)
{
  const auto p = paths.unchecked<3>();
  const auto t = times.unchecked<1>();
  const auto c = centre.unchecked<1>();
  const auto u = axis.unchecked<1>();
  const Index n = t.shape(0);
  check(
    n > 0 && p.shape(1) == n && p.shape(2) == 2 && c.shape(0) == 2 && u.shape(0) == 2 &&
    cruise > 0.);
  const double speed = std::abs(velocity);
  const double sign = (velocity > 0.) - (velocity < 0.);
  const double weight = std::max(.10, 1. - std::max(0., age - .16) / .75);
  std::vector<std::array<double, 2>> limits(n);
  for (Index k = 0; k < n; ++k) {
    const double h = t(k) + std::clamp(age, 0., .75);
    const double extent = cruise * h + .35;
    const double ramp = std::min(h, (speed + cruise) / 12.);
    const double recover = (speed + cruise) * ramp - 6. * ramp * ramp;
    limits[k] = {extent, recover * confidence * std::min(1., speed / cruise) - extent};
  }
  Array result(p.shape(0));
  auto risk = result.mutable_unchecked<1>();
  for (Index i = 0; i < p.shape(0); ++i) {
    double peak = 0., sum = 0.;
    for (Index k = 0; k < n; ++k) {
      const double x = p(i, k, 0) - c(0), y = p(i, k, 1) - c(1);
      const double a = x * u(0) + y * u(1), b = y * u(0) - x * u(1);
      const double gap = std::max({0., std::abs(a) - limits[k][0], limits[k][1] - sign * a});
      const double penalty = std::max(0., 1.02 - std::sqrt(b * b + gap * gap));
      peak = std::max(peak, penalty);
      sum += penalty;
    }
    risk(i) = weight * (4. * peak + 6. * sum / n);
  }
  return result;
}

Array walls(
  const Array & grid, const Array & rotation, const Array & offset, const Array & position,
  const Array & paths, double resolution)
{
  const auto map = grid.unchecked<2>();
  const auto rot = rotation.unchecked<2>();
  const auto shift = offset.unchecked<1>();
  const auto start = position.unchecked<1>();
  const auto p = paths.unchecked<3>();
  check(
    rot.shape(0) == 2 && rot.shape(1) == 2 && shift.shape(0) == 2 && start.shape(0) == 2 &&
    p.shape(1) > 1 && p.shape(2) == 2 && resolution > 0. && std::isfinite(resolution));
  Array result(p.shape(0));
  auto out = result.mutable_unchecked<1>();
  double longest = 0.;
  for (Index i = 0; i < p.shape(0); ++i) {
    for (Index k = 1; k < p.shape(1); ++k) {
      const double x = p(i, k, 0) - p(i, k - 1, 0), y = p(i, k, 1) - p(i, k - 1, 1);
      longest = std::max(longest, x * x + y * y);
    }
  }
  const double samples = std::ceil(std::sqrt(longest) / (.5 * resolution));
  check(samples <= 4096.);
  const int stride = std::max(1, static_cast<int>(samples));
  for (Index i = 0; i < p.shape(0); ++i) {
    const auto clearance = [&](double a, double b) {
      const double x = start(0) + a, y = start(1) + b;
      const double u = (x * rot(0, 0) + y * rot(1, 0) + shift(0)) / resolution;
      const double v = (x * rot(0, 1) + y * rot(1, 1) + shift(1)) / resolution;
      if (!(0. <= u && u < map.shape(1) && 0. <= v && v < map.shape(0))) {
        return 0.;
      }
      return map(static_cast<Index>(v), static_cast<Index>(u));
    };
    out(i) = clearance(p(i, p.shape(1) - 1, 0), p(i, p.shape(1) - 1, 1));
    for (Index k = 1; k < p.shape(1) && out(i) > 0.; ++k) {
      const double x = p(i, k - 1, 0), y = p(i, k - 1, 1);
      const double dx = p(i, k, 0) - x, dy = p(i, k, 1) - y;
      for (int a = 0; a < stride; ++a) {
        const double f = static_cast<double>(a) / stride;
        out(i) = std::min(out(i), clearance(x + dx * f, y + dy * f));
      }
    }
  }
  return result;
}
}  // namespace

PYBIND11_MODULE(_srm27_guard, module)
{
  module.def("sweep", &sweep);
  module.def(
    "travel", &travel, py::arg("commands"), py::arg("measured"), py::arg("queued"),
    py::arg("delay"), py::arg("brake"), py::arg("accel"), py::arg("cut"), py::arg("samples"),
    py::arg("split_power") = false);
  module.def("safer_stops", &saferStops);
  module.def("turn_risk", &turnRisk);
  module.def("walls", &walls);
  module.def("components", &components);
  module.def("centres", &centres);
}
