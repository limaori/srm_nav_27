// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#ifndef SRM27_NAV_SMOOTHER__SRC__PATH_JOINS_HPP_
#define SRM27_NAV_SMOOTHER__SRC__PATH_JOINS_HPP_

#include <cstddef>
#include <vector>

#include "minimumSnap.hpp"

namespace srm27_nav_smoother::detail
{

// Only pin intermediate goals shared by consecutive legs. Keep the solver's
// start/stop conditions, free through velocities and automatic detour boxes.
inline void pinPathJoins(
  MinimumSnap::SolveInput & input, const std::vector<std::size_t> & joins)
{
  if (joins.empty()) {
    return;
  }
  auto items = input.getItems();
  for (const auto index : joins) {
    auto & item = items.at(index);
    item.autoCorridor = false;
    item.corridor = {item.xy.x(), item.xy.y(), item.xy.x(), item.xy.y()};
  }
  input.setItems(items);
}

}  // namespace srm27_nav_smoother::detail

#endif  // SRM27_NAV_SMOOTHER__SRC__PATH_JOINS_HPP_
