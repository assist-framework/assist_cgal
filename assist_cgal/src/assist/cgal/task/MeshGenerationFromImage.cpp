#include <assist/cgal/task/MeshGenerationFromImage.h>
#include <assist/core/ObjectFactory.h>

namespace assist::cgal {

int MeshGenerationFromImageClass = core::ObjectFactory::RegisterObject()
.add<MeshGenerationFromImage>("MeshGenerationFromImage");

}
