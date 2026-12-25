#pragma once

#include "CGLib/Math/Core/Vector3d.h"

#include <array>
#include <cstddef>

namespace Phantom::Physics::Detail {

template<class Function>
void forCells(glm::ivec3 size, Function visit)
{
	std::size_t index = 0;
	for (int z = 0; z < size.z; ++z) {
		for (int y = 0; y < size.y; ++y) {
			for (int x = 0; x < size.x; ++x, ++index) {
				visit(glm::ivec3(x, y, z), index);
			}
		}
	}
}

template<class Function>
void forNeighbors(glm::ivec3 size, glm::ivec3 cell, std::size_t index, Function visit)
{
	const std::array<std::size_t, 3> stride{1, static_cast<std::size_t>(size.x),
		static_cast<std::size_t>(size.x) * size.y};
	for (int axis = 0; axis < 3; ++axis) {
		if (cell[axis] > 0) visit(index - stride[axis]);
		if (cell[axis] + 1 < size[axis]) visit(index + stride[axis]);
	}
}

}
