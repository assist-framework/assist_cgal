#include <assist/cgal/task/MeshGenerationFromImage.inl>
#include <assist/core/ObjectFactory.h>

namespace assist::cgal {

int MeshGenerationFromImageClass = core::RegisterObject("MeshGenerationFromImage")
        .add_task<MeshGenerationFromImage>();

}