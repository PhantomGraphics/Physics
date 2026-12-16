#pragma once

#include "CGLib/File/Core/PlyStream.h"

#include <algorithm>

namespace Phantom::Physics {

/// Selects scalar particle attributes from the vertex element of a PLY recording.
class FluidParticlePly {
public:
    static constexpr size_t missing = static_cast<size_t>(-1);

    bool readHeader(std::istream& stream)
    {
        if (!File::readPlyHeader(stream, header)) return false;
        const auto found = std::find_if(header.elements.begin(), header.elements.end(),
            [](const File::PlyElement& element) { return element.name == "vertex"; });
        vertexIndex = found == header.elements.end() ? missing : static_cast<size_t>(found - header.elements.begin());
        return true;
    }

    bool hasVertices() const { return vertexIndex != missing; }
    size_t count() const { return header.elements[vertexIndex].count; }

    size_t field(std::string_view name) const
    {
        const auto& fields = header.elements[vertexIndex].fields;
        const auto found = std::find_if(fields.begin(), fields.end(),
            [&](const File::PlyField& field) { return !field.countType && field.name == name; });
        return found == fields.end() ? missing : static_cast<size_t>(found - fields.begin());
    }

    bool readVertices(std::istream& stream, const File::PlyRowSink& sink) const
    {
        for (size_t i = 0; i < vertexIndex; ++i)
            if (!File::readPlyRows(stream, header.encoding, header.elements[i])) return false;
        return File::readPlyRows(stream, header.encoding, header.elements[vertexIndex], sink);
    }

private:
    File::PlyHeader header;
    size_t vertexIndex = missing;
};

}
