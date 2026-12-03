// Drippy - rain on a surface, scrubbable on the timeline.
// Copyright (C) 2026 Cornelius Dammrich
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program. If not, see <https://www.gnu.org/licenses/>.
//
// This file is also conveyed by its author, the sole copyright holder,
// under a separate proprietary licence as part of the Drippy plugins for
// Cinema 4D and Houdini. That does not affect your rights under the GPL above.

// How many members an aggregate has, counted by how many values it can be
// brace-initialised with.
//
// Unlike its size this moves with every member added, however small: a bool
// added where a struct had padding left its size where it was, and the size
// checks that guarded the plan file and the settings table let it through
// (the audit of 2026-09-24).
#pragma once

#include <cstddef>
#include <type_traits>
#include <utility>

namespace drippy {
namespace fields {

// Converts to anything, so it can stand for any one member. Declared only:
// it is never called, only asked about in decltype.
struct Any {
  template <class T>
  operator T() const noexcept;
};

template <class T, class Seq, class = void>
struct Takes : std::false_type {};

template <class T, std::size_t... I>
struct Takes<T, std::index_sequence<I...>,
             std::void_t<decltype(T{(static_cast<void>(I), Any{})...})>>
    : std::true_type {};

template <class T, std::size_t N = 0>
constexpr std::size_t Count() {
  if constexpr (Takes<T, std::make_index_sequence<N + 1>>::value) {
    return Count<T, N + 1>();
  } else {
    return N;
  }
}

}  // namespace fields

template <class T>
constexpr std::size_t FieldCount() {
  return fields::Count<T>();
}

}  // namespace drippy
