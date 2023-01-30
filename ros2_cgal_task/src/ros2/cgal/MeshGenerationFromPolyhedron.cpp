#include <ros2/cgal/MeshGenerationFromPolyhedron.inl>
#include <ros2/flow/ObjectFactory.h>

namespace ros2::cgal {

    int MeshGenerationFromPolyhedronClass = flow::RegisterObject("MeshGenerationFromPolyhedron")
            .add<MeshGenerationFromPolyhedron>();

}