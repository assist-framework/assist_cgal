#include <assist/cgal/task/MeshGenerationFromPolyhedron.inl>
#include <assist/core/ObjectFactory.h>

namespace assist::cgal {

    int MeshGenerationFromPolyhedronClass = core::RegisterObject("MeshGenerationFromPolyhedron")
            .add_task<MeshGenerationFromPolyhedron>();

}