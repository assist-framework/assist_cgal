#include <assist/cgal/task/Refine2DMesh.inl>
#include <assist/core/ObjectFactory.h>

namespace assist::cgal {

    int Refine2DMeshClass = core::RegisterObject("Refine2DMesh")
            .add_task<Refine2DMesh>();

}