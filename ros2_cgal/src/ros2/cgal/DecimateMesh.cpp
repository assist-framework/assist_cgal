#include <ros2/cgal/DecimateMesh.inl>
#include <ros2/flow/ObjectFactory.h>

namespace ros2::cgal {

    int DecimateMeshClass = flow::RegisterObject("DecimateMesh")
            .add<DecimateMesh>();

}