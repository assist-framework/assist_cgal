#include <ros2/cgal/MeshGenerationFromImage.inl>
#include <ros2/flow/ObjectFactory.h>

namespace ros2::cgal {

int VolumicImageSelectorClass = flow::RegisterObject("MeshGenerationFromImage")
        .add<MeshGenerationFromImage>();

}