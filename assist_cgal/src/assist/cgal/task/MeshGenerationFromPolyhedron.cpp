#include <assist/cgal/task/MeshGenerationFromPolyhedron.h>
#include <assist/core/ObjectFactory.h>

namespace assist::cgal {

int MeshGenerationFromPolyhedronClass = core::ObjectFactory::RegisterObject()
.add<MeshGenerationFromPolyhedron>("MeshGenerationFromPolyhedron");

}
