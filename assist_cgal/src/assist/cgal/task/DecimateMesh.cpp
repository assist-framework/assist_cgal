#include <assist/cgal/task/DecimateMesh.inl>
#include <assist/core/ObjectFactory.h>

namespace assist::cgal {

    int DecimateMeshClass = core::RegisterObject("DecimateMesh")
            .add_task<DecimateMesh>();

}